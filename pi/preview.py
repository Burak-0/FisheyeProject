#!/usr/bin/env python3
"""Laptop view of independent SSH cameras or timed pairs from the collection servers."""
import argparse
import shlex
import signal
import subprocess
from threading import Event, Thread
import time

from transport import capture, read_bytes

try:
    from PyQt6.QtCore import Qt, QTimer
    from PyQt6.QtGui import QImage, QPixmap
    from PyQt6.QtWidgets import QApplication, QGridLayout, QLabel, QWidget
except ImportError:
    raise SystemExit('Install the laptop viewer with sudo pacman -S --needed python-pyqt6')


# Request one frame at a time so a slow link never queues a stream of old images.
CAMERA = """
import sys
print('connected', flush=True)
output = sys.stdout.buffer
sys.stdout = sys.stderr
from rig import Camera
try:
    camera = Camera((640, 480), None)
except Exception as exc:
    print(f'{type(exc).__name__}: {exc}', file=sys.stderr)
    if isinstance(exc, ModuleNotFoundError) and exc.name == 'picamera2':
        output.write(b'Missing Picamera2. Run sudo apt install python3-picamera2 on this Pi.\\n')
    else:
        output.write(b'Camera startup failed. Check the terminal.\\n')
    output.flush()
    sys.exit(1)
output.write(b'ready\\n')
output.flush()
try:
    while sys.stdin.buffer.read(1):
        frame = camera.cam.capture_array('main')
        output.write(frame.tobytes())
        output.flush()
finally:
    camera.close()
"""


def stream(dest, index, views, logged_in, stop, processes):
    command = 'cd ~/fisheye && python3 -c ' + shlex.quote(CAMERA)
    try:
        print(f'Connecting to {dest}. Enter the SSH password here if prompted.', flush=True)
        with subprocess.Popen(['ssh', '-T', '-o', 'ConnectTimeout=6', dest, command],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE) as ssh:
            processes.append(ssh)
            if ssh.stdout.readline() != b'connected\n':
                raise ValueError('SSH failed. Check the terminal.')
            views[index] = 'Starting camera…'
            logged_in.set()
            status = ssh.stdout.readline()
            if status != b'ready\n':
                views[index] = dest + '\n' + (status.decode(errors='replace').strip() or 'Camera startup failed. Check the terminal.')
                return
            while not stop.is_set():
                ssh.stdin.write(b'F')
                ssh.stdin.flush()
                data = read_bytes(ssh.stdout, 640*480*3)
                views[index] = time.monotonic(), (640, 480), data
    except (OSError, ValueError) as exc:
        views[index] = f'{exc}\nCheck the terminal and stop any running rig.py server.'
    finally:
        logged_in.set()


def pairs(args, views, stop):
    while not stop.is_set():
        try:
            meta, top, bottom = capture(args.host, args.port, 'pair', args.lead_ms)
            views[0] = time.monotonic(), (meta['width'], meta['height']), top, bottom, meta
        except (OSError, ValueError) as exc:
            views[0] = str(exc)
            stop.wait(0.5)


class Preview(QWidget):
    def __init__(self, views, folder=None, save_pair=None):
        super().__init__()
        self.views = views
        self.folder = folder
        self.save_pair = save_pair
        self.current = None
        self.last = [None, None]
        self.setWindowTitle('Fisheye cameras')
        self.setStyleSheet('background: #141920; color: #e7edf3; font-size: 15px')
        grid = QGridLayout(self)
        self.images = []
        screen = self.screen().availableGeometry()
        width = min(640, (screen.width()-48)//2, (screen.height()-180)*4//3)
        for i, title in enumerate(('A   /   Upper camera', 'B   /   Lower camera')):
            grid.addWidget(QLabel(title), 0, i)
            image = QLabel('Waiting for camera…')
            image.setAlignment(Qt.AlignmentFlag.AlignCenter)
            image.setStyleSheet('background: #080b10')
            image.setWordWrap(True)
            image.setFixedSize(width, width*3//4)
            self.images.append(image)
            grid.addWidget(image, 1, i)
        self.status = QLabel('Independent setup views' if len(views) == 2 else 'Waiting for a pair…')
        self.action = QLabel('Space saves this pair' if folder else 'Preview only')
        grid.addWidget(self.status, 2, 0)
        grid.addWidget(self.action, 2, 1)
        grid.addWidget(QLabel('Q or Esc closes the preview'), 3, 0)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(40)

    def refresh(self):
        for i, view in enumerate(self.views):
            paired = len(self.views) == 1
            if isinstance(view, tuple) and time.monotonic() - view[0] > 2:
                view = 'No fresh frame. Check the connection.'
            if self.last[i] is view:
                continue
            self.last[i] = view
            if paired:
                self.current = None
            if isinstance(view, str):
                for image in self.images if paired else [self.images[i]]:
                    image.setText(view)
                if paired:
                    self.status.setText('Retrying capture…')
                continue
            if view is None:
                continue
            w, h = view[1]
            if paired:
                self.current = view
                meta = view[4]
                source = 'Replay' if meta['replay'] else 'Live'
                self.status.setText(f'{source}   ·   {w} × {h}   ·   skew {meta["skew_ns"]/1e6:.1f} ms')
            for j, data in enumerate(view[2:4], i):
                image = QImage(data, w, h, 3*w, QImage.Format.Format_BGR888)
                label = self.images[j]
                label.setPixmap(QPixmap.fromImage(image).scaled(
                    label.size(), Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in (Qt.Key.Key_Q, Qt.Key.Key_Escape):
            self.close()
        elif event.key() == Qt.Key.Key_Space and self.folder:
            if self.current is None or time.monotonic() - self.current[0] > 2:
                self.action.setText('Wait for a fresh pair')
                return
            try:
                n = self.save_pair(self.folder, *self.current[1:4])
                print(f'Pair {n} skew {self.current[4]["skew_ns"]/1e6:.2f} ms')
                self.action.setText(f'Saved pair {n}   ·   Space to save the next pair')
                self.current = None
            except OSError as exc:
                self.action.setText(str(exc))


def run(hosts=None, args=None, save_pair=None):
    app = QApplication([])
    stop = Event()
    views = ['Check the terminal for SSH prompts'] * 2 if hosts else [None]
    window = Preview(views, args.collect if args else None, save_pair)
    window.show()
    processes = []
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    if hosts:
        # Avoid overlapping password prompts on the same terminal.
        def connect():
            for i, host in enumerate(hosts):
                if stop.is_set():
                    break
                ready = Event()
                Thread(target=stream, args=(host, i, views, ready, stop, processes), daemon=True).start()
                ready.wait()
        Thread(target=connect, daemon=True).start()
    else:
        Thread(target=pairs, args=(args, views, stop), daemon=True).start()
    try:
        app.exec()
    finally:
        stop.set()
        for ssh in processes:
            if ssh.poll() is None:
                ssh.terminate()
                ssh.wait()


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('top', help='user@upper-pi')
    ap.add_argument('bottom', help='user@lower-pi')
    a = ap.parse_args()
    run(hosts=(a.top, a.bottom))
