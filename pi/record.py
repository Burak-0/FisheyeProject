#!/usr/bin/env python3
"""Record colour and depth at measured positions, for ./slam.sh.

  python3 pi/record.py --host PI_B --out hardware/slam/run1

Mark the positions on the floor first. At every stop type the offset from the start in cm,
RIGHT [FORWARD], and hold the rig still until Saved appears. Finish at the start to close the loop.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from transport import capture


def position(text, first):
    values = [float(v) for v in text.split()] or [0.]
    if len(values) == 1:
        values.append(0.)
    if len(values) != 2 or not all(map(math.isfinite, values)):
        raise ValueError('Type one or two numbers: RIGHT [FORWARD]')
    if first and any(values):
        raise ValueError('Take the first picture at 0')
    return values


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='127.0.0.1', help='bottom Pi address')
    ap.add_argument('--port', type=int, default=5602)
    ap.add_argument('--lead-ms', type=int, default=300)
    ap.add_argument('--out', type=Path, required=True, help='new folder for this recording')
    a = ap.parse_args()
    if a.out.exists() and any(a.out.iterdir()):
        ap.error(f'{a.out} is not empty. Use a new folder for every recording.')
    a.out.mkdir(parents=True, exist_ok=True)
    with (a.out / 'positions.csv').open('w', newline='') as f:
        log = csv.writer(f)
        log.writerow(['file', 'right_cm', 'forward_cm'])
        n = 0
        while True:
            text = input('Position (cm), q = quit> ').strip()
            if text.lower() == 'q':
                break
            try:
                right, forward = position(text, n == 0)
                meta, rgb, depth = capture(a.host, a.port, 'rgbd', a.lead_ms)
            except (OSError, ValueError) as exc:
                print(f'Not saved: {exc}')
                continue
            shape = meta['height'], meta['width']
            depth = np.frombuffer(depth, '<f4').reshape(shape)
            name = f'{n:03d}.npz'
            np.savez(a.out / name, meta=json.dumps(meta), depth=depth,
                     rgb=np.frombuffer(rgb, np.uint8).reshape(*shape, 3))
            log.writerow([name, right, forward])
            f.flush()
            n += 1
            print(f'Saved {n}: right {right:g}, forward {forward:g} cm, '
                  f'valid depth {np.isfinite(depth).mean():.1%}')
    print(f'{n} stops in {a.out}')


if __name__ == '__main__':
    main()
