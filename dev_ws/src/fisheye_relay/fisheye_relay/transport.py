"""One TCP connection per trigger. A JSON line precedes fixed-size raw planes."""
import json
import math
import socket
import time

TIMEOUT = 60  # One answer. A Pi 1 can need more than 13 s for a frame.
CONNECT_TIMEOUT = 5
MAX_HEADER = 65536
PROBES = 3


def clock_ns():
    # Same time base as libcamera SensorTimestamp. Independent of NTP steps.
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def line(fields):
    data = json.dumps(fields, allow_nan=False, separators=(',', ':')).encode() + b'\n'
    if len(data) > MAX_HEADER:
        raise ValueError('Header too long')
    return data


def header(stream):
    data = stream.readline(MAX_HEADER + 1)
    if len(data) > MAX_HEADER or not data.endswith(b'\n'):
        raise ValueError('Incomplete or oversized header')
    return json.loads(data)


def measure_clock(sock, stream):
    """Estimate peer minus local boot time. Prefer the least delayed exchange."""
    samples = []
    for i in range(PROBES):
        t1 = clock_ns()
        sock.sendall(line(dict(probe=i)))
        reply = header(stream)
        t4 = clock_ns()
        if not isinstance(reply, dict) or reply.get('probe') != i:
            raise ValueError('Clock probe failed. Update both Pis and the laptop.')
        t2, t3 = reply['received_ns'], reply['sent_ns']
        if type(t2) is not int or type(t3) is not int or not 0 <= t2 <= t3:
            raise ValueError('Invalid clock probe timestamps')
        delay = (t4 - t1) - (t3 - t2)
        offset = ((t2 - t1) + (t3 - t4)) // 2
        if delay >= 0:
            samples.append((delay, offset))
    if not samples:
        raise ValueError('No usable clock probe')
    return min(samples)


def receive_trigger(conn, stream):
    for i in range(PROBES):
        probe = header(stream)
        received = clock_ns()
        if probe != {'probe': i}:
            raise ValueError('Missing clock probe. Update both Pis and the laptop.')
        conn.sendall(line(dict(probe=i, received_ns=received, sent_ns=clock_ns())))
    return header(stream)


def read_bytes(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise ValueError(f'Truncated frame ({len(data)}/{size} bytes)')
    return data


def pixels(meta):
    w, h = meta['width'], meta['height']
    if not (type(w) is int and type(h) is int and 0 < w <= 4096 and 0 < h <= 3072):
        raise ValueError('Invalid image size')
    return w*h


def response(stream, request, kind):
    meta = header(stream)
    if not isinstance(meta, dict):
        raise ValueError('Invalid reply')
    if 'error' in meta:
        raise ValueError(str(meta['error']))
    if meta.get('kind') != kind or meta.get('target_ns') != request['target_ns']:
        raise ValueError('Wrong frame or capture mode')
    if type(meta['stamp_ns']) is not int or not 0 <= meta['stamp_ns'] - request['target_ns'] <= 1000000000:
        raise ValueError('Stale frame or clocks out of sync')
    return meta


def validate_rgbd(meta):
    w, h = meta['width'], meta['height']
    fx, fy, cx, cy = meta['intrinsics']
    q = meta['rotation']
    if (not all(math.isfinite(v) for v in (fx, fy, cx, cy)) or min(fx, fy) <= 0 or
            len(q) != 4 or not math.isclose(sum(v*v for v in q), 1, abs_tol=1e-5)):
        raise ValueError('Invalid camera model')
    for x, y, bw, bh, z in meta['objects']:
        if (not all(type(i) is int for i in (x, y, bw, bh)) or
                not (0 <= x < x+bw <= w and 0 <= y < y+bh <= h and 0 < z < math.inf)):
            raise ValueError('Invalid object')


def connect(host, port):
    sock = socket.create_connection((host, port), timeout=CONNECT_TIMEOUT)
    sock.settimeout(TIMEOUT)
    return sock


def capture(host, port=5602, mode='rgbd', lead_ms=300):
    with connect(host, port) as sock:
        with sock.makefile('rb') as stream:
            delay, offset = measure_clock(sock, stream)
            target = clock_ns() + lead_ms * 1000000
            request = dict(mode=mode, target_ns=target + offset)
            sock.sendall(line(request))
            meta = response(stream, request, mode)
            n = pixels(meta)
            skew, top_delay = meta['skew_ns'], meta['top_rtt_ns']
            if type(skew) is not int or type(top_delay) is not int or min(skew, top_delay) < 0:
                raise ValueError('Invalid stereo timing metadata')
            # Only ROS needs civil time. Translate B's exposure to the laptop clock.
            wall_offset = time.time_ns() - clock_ns()
            meta['stamp_ns'] += wall_offset - offset
            meta['target_ns'] = target + wall_offset
            meta['bottom_rtt_ns'] = delay
            if mode == 'rgbd':
                validate_rgbd(meta)
                return meta, read_bytes(stream, n*3), read_bytes(stream, n*4)
            return meta, read_bytes(stream, n*3), read_bytes(stream, n*3)
