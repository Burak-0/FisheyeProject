#!/usr/bin/env python3
"""Run one copy per Pi. Top sends gray to bottom. Bottom serves RGBD to the laptop."""
import argparse
import hashlib
import math
from pathlib import Path
import socket
import subprocess
import sys
import time

from transport import (TIMEOUT, clock_ns, header, line, measure_clock, pixels,
                       read_bytes, receive_trigger, response)


class Camera:
    def __init__(self, size, replay):
        self.cam = None
        if replay:
            from PIL import Image
            with Image.open(replay) as img:
                if img.size != size:
                    raise ValueError(f'Expected {size}, got {img.size}')
                self.raw = img.convert('RGB').tobytes('raw', 'BGR')
            return

        from picamera2 import Picamera2
        self.cam = Picamera2()
        # Picamera2 RGB888 has B,G,R byte order, as expected by OpenCV.
        config = self.cam.create_video_configuration(
            main={'format': 'RGB888', 'size': size}, buffer_count=3,
            controls={'FrameRate': 15.0})
        self.cam.configure(config)
        if tuple(self.cam.camera_configuration()['main']['size']) != size:
            raise ValueError('Camera output must match the calibration resolution')
        self.cam.start()
        time.sleep(2)

    def grab(self, target):
        if self.cam is None:
            time.sleep(max(0, (target - clock_ns()) / 1e9))
            return target, self.raw
        time.sleep(max(0, (target - clock_ns()) / 1e9 - 0.1))
        # Use the first exposure at or after the trigger. Release every request.
        while clock_ns() <= target + 1000000000:
            req = self.cam.capture_request()
            try:
                meta = req.get_metadata()
                stamp = meta.get('SensorTimestamp')
                if stamp is None:
                    stamp = meta['FrameWallClock'] - (time.time_ns() - clock_ns())
                if stamp >= target:
                    return int(stamp), req.make_array('main').tobytes()
            finally:
                req.release()
        raise ValueError('Camera timeout. Check sensor timestamps.')

    def close(self):
        if self.cam:
            self.cam.stop()
            self.cam.close()


class Worker:
    def __init__(self, args):
        path = Path(__file__).parent / 'build' / 'stereo'
        self.calib = hashlib.sha256(args.calibration.read_bytes()).hexdigest()
        self.proc = subprocess.Popen([
            str(path), args.role, str(args.calibration), str(args.width),
            str(args.disparities), str(args.block), str(args.min_area), str(args.max_depth), '1'
        ], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            self.info = header(self.proc.stdout)
            self.n = pixels(self.info)
        except Exception:
            self.close()
            raise

    def run(self, raw, gray=None):
        # The worker expects exactly one fixed-size image per camera.
        w, h = self.info['input']
        if len(raw) != w*h*3 or (gray is not None and len(gray) != self.n):
            raise ValueError('Unexpected frame length')
        self.proc.stdin.write(raw)
        if gray is not None:
            self.proc.stdin.write(gray)
        self.proc.stdin.flush()
        if gray is None:
            return {}, [read_bytes(self.proc.stdout, self.n)]
        objects = header(self.proc.stdout)
        return {'objects': objects}, [read_bytes(self.proc.stdout, self.n*3),
                                      read_bytes(self.proc.stdout, self.n*4)]

    def close(self):
        self.proc.terminate()
        self.proc.wait()
        self.proc.stdin.close()
        self.proc.stdout.close()


def serve_one(args, camera, worker, request):
    mode = 'rgbd' if worker else 'pair'
    if not isinstance(request, dict) or request.get('mode') != mode:
        raise ValueError(f'This board is in {mode} mode')
    target = request['target_ns']
    if type(target) is not int or not 0 < target - clock_ns() < 5000000000:
        raise ValueError('Trigger arrived late or too far ahead. Check the trigger lead time.')
    info = worker.info if worker else dict(width=args.width, height=args.height)
    result = dict(info, target_ns=target, replay=bool(args.replay),
                  calibration=worker.calib if worker else '')
    if args.role == 'top':
        stamp, raw = camera.grab(target)
        planes = worker.run(raw)[1] if worker else [raw]
        result.update(kind='top', stamp_ns=stamp)
        return result, planes

    # Both cameras aim for the same instant, each in its own boot clock.
    with socket.create_connection((args.top, args.top_port), timeout=TIMEOUT) as sock:
        with sock.makefile('rb') as stream:
            delay, offset = measure_clock(sock, stream)
            if target <= clock_ns():
                raise ValueError('Trigger arrived late. Increase the trigger lead time.')
            top_request = dict(mode=mode, target_ns=target + offset)
            sock.sendall(line(top_request))
            stamp, raw = camera.grab(target)
            top = response(stream, top_request, 'top')
            for key in ('width', 'height', 'calibration', 'replay'):
                if top[key] != result[key]:
                    raise ValueError(f'Camera settings differ: {key}')
            # Report the exposure difference for each pair, including still scenes.
            skew = abs(top['stamp_ns'] - offset - stamp)
            upper = read_bytes(stream, pixels(top) * (1 if worker else 3))
    result.update(kind=mode, stamp_ns=stamp, skew_ns=skew, top_rtt_ns=delay)
    if not worker:
        return result, [upper, raw]
    start = time.monotonic()
    meta, planes = worker.run(raw, upper)
    result.update(meta, compute_ms=round(1000*(time.monotonic()-start), 2))
    return result, planes


def handle(conn, args, camera, worker):
    conn.settimeout(TIMEOUT)
    try:
        with conn.makefile('rb') as stream:
            request = receive_trigger(conn, stream)
        meta, planes = serve_one(args, camera, worker, request)
        reply = line(meta)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f'Frame rejected: {exc}', file=sys.stderr)
        if worker and worker.proc.poll() is not None:
            raise RuntimeError('Stereo worker exited') from exc
        conn.sendall(line({'error': str(exc)}))
        return
    conn.sendall(reply)
    for plane in planes:
        conn.sendall(plane)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('role', choices=['top', 'bottom'])
    ap.add_argument('--bind', default='127.0.0.1', help='local Ethernet address')
    ap.add_argument('--top', default='127.0.0.1', help='address of the upper Pi')
    ap.add_argument('--top-port', type=int, default=5601)
    ap.add_argument('--port', type=int, default=5602, help='bottom Pi port')
    options = ap.add_mutually_exclusive_group(required=True)
    options.add_argument('--calibration', type=Path, help='calibration.yml for this pair')
    options.add_argument('--collect', action='store_true', help='raw pair mode for calibration')
    ap.add_argument('--width', type=int, default=640, help='output width or capture width in collect mode')
    ap.add_argument('--height', type=int, default=480, help='capture height in collect mode')
    ap.add_argument('--disparities', type=int, default=48)
    ap.add_argument('--block', type=int, default=9)
    ap.add_argument('--min-area', type=int, default=500)
    ap.add_argument('--max-depth', type=float, default=3.5)
    ap.add_argument('--replay', type=Path, help='use a saved image instead of a CSI camera')
    a = ap.parse_args()
    if sys.byteorder != 'little':
        ap.error('Expected little-endian float32 depth')
    if a.min_area < 1 or not 0 < a.max_depth < math.inf:
        ap.error('Invalid detection limits')
    if not (0 < a.width <= 4096 and 0 < a.height <= 3072):
        ap.error('Invalid camera dimensions')
    worker = None
    camera = None
    try:
        if not a.collect:
            worker = Worker(a)
        size = tuple(worker.info['input']) if worker else (a.width, a.height)
        camera = Camera(size, a.replay)
        port = a.top_port if a.role == 'top' else a.port
        with socket.create_server((a.bind, port)) as server:
            print(f'{a.role} ready on {a.bind}:{port}, input {size}, replay={bool(a.replay)}', flush=True)
            while True:
                conn, _ = server.accept()
                with conn:
                    try:
                        handle(conn, a, camera, worker)
                    except OSError as exc:
                        print(f'Connection closed: {exc}', file=sys.stderr)
    except KeyboardInterrupt:
        pass
    finally:
        if camera:
            camera.close()
        if worker:
            worker.close()


if __name__ == '__main__':
    main()
