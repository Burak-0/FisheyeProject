#!/usr/bin/env python3
"""Laptop check without ROS. Use --collect DIR to save raw calibration pairs."""
import argparse
from pathlib import Path
import time

from transport import capture


def save_pair(folder, size, first, second):
    from PIL import Image
    n = 0
    while any(folder.glob(f'cam*_{n:02d}.png')):
        n += 1
    for i, data in enumerate((first, second), 1):
        img = Image.frombytes('RGB', size, data, 'raw', 'BGR')
        img.save(folder / f'cam{i}_{n:02d}.png')
    print(f'Saved pair {n} in {folder}')
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1', help='bottom Pi address')
    ap.add_argument('--port', type=int, default=5602)
    ap.add_argument('--collect', type=Path, metavar='DIR')
    ap.add_argument('--preview', action='store_true', help='show live raw pairs, Space saves with --collect')
    ap.add_argument('--lead-ms', type=int, default=300)
    a = ap.parse_args()
    if a.collect:
        a.collect.mkdir(parents=True, exist_ok=True)
    if a.preview:
        from preview import run
        return run(args=a, save_pair=save_pair)
    while True:
        if a.collect and input('Move the board, hold still. ENTER = capture, q = quit: ').strip() == 'q':
            break
        start = time.monotonic()
        try:
            meta, first, second = capture(a.host, a.port, 'pair' if a.collect else 'rgbd', a.lead_ms)
        except (OSError, ValueError) as exc:
            if not a.collect:
                raise SystemExit(str(exc))
            print(exc)
            continue
        size = meta['width'], meta['height']
        print(f'{size}  skew {meta["skew_ns"]/1e6:.2f} ms  round trip {(time.monotonic()-start)*1000:.0f} ms')
        print(f'Clock probe RTT: laptop to B {meta["bottom_rtt_ns"]/1e6:.2f} ms, '
              f'B to A {meta["top_rtt_ns"]/1e6:.2f} ms')
        if not a.collect:
            print(f'Bottom processing {meta["compute_ms"]} ms, replay={meta["replay"]}')
            for i, (x, y, w, h, z) in enumerate(meta['objects'], 1):
                print(f'#{i}  ({x}, {y})  {w}x{h}  {z:.4f} m')
            break
        save_pair(a.collect, size, first, second)


if __name__ == '__main__':
    main()
