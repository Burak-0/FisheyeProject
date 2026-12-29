#!/usr/bin/env python3
"""Laptop check without ROS. Use --collect DIR to save raw calibration pairs."""
import argparse
from array import array
import math
from pathlib import Path
from statistics import median
import sys
import time

from transport import capture


def depths(raw):
    depth = array('f', raw)
    if sys.byteorder != 'little':
        depth.byteswap()
    return depth


def centre_patch(size):
    w, h = size
    side = min(40, w, h)
    return (w-side)//2, (h-side)//2, side


def depth_summary(size, raw):
    w, h = size
    depth = depths(raw)
    valid = sum(0 < z < math.inf for z in depth)
    x, y, side = centre_patch(size)
    centre = [z for row in range(y, y+side)
              for z in depth[row*w+x:row*w+x+side] if 0 < z < math.inf]
    distance = f'{median(centre):.4f} m' if centre else 'no valid depth'
    return (f'Valid depth {valid}/{w*h} ({valid/(w*h):.1%})  '
            f'centre {side}x{side} median {distance} ({len(centre)}/{side*side} pixels)')


def inspect_depth(size, rgb, raw, objects, target):
    """Compare one rectified frame with its depth at a measured distance."""
    from PIL import Image, ImageDraw
    w, h = size
    lo, hi = target*0.9, target*1.1
    # The comparison colours do not affect matching, detection or the median.
    codes = bytes(0 if not 0 < z < math.inf else 1 if z < lo else 2 if z <= hi else 3
                  for z in depths(raw))
    depth = Image.frombytes('P', size, codes)
    depth.putpalette([0, 0, 0, 255, 128, 48, 40, 220, 120, 65, 125, 240])
    panel = Image.new('RGB', (2*w, h+60), '#141920')
    panel.paste(Image.frombytes('RGB', size, rgb))
    panel.paste(depth.convert('RGB'), (w, 0))
    draw = ImageDraw.Draw(panel)
    x, y, side = centre_patch(size)
    for offset in (0, w):
        draw.rectangle((x+offset, y, x+offset+side-1, y+side-1), outline='yellow')
        for i, (a, b, width, height, z) in enumerate(objects, 1):
            draw.rectangle((a+offset, b, a+offset+width-1, b+height-1), outline='white')
            if not offset:
                draw.text((min(a, w-72), max(0, b-16)), f'#{i} {z:.2f} m',
                          fill='white', stroke_width=2, stroke_fill='black')
    draw.text((8, h+8), 'Yellow = centre median     White = detected regions')
    draw.text((w+8, h+8), f'Green = {lo:.2f} to {hi:.2f} m     Black = unmatched')
    draw.text((w+8, h+30), 'Orange = closer     Blue = farther')
    return panel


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
    ap.add_argument('--inspect', type=float, metavar='METRES',
                    help='save a colour and depth comparison to hardware/inspection.png')
    ap.add_argument('--lead-ms', type=int, default=300)
    a = ap.parse_args()
    if a.inspect is not None and (a.collect or a.preview or not 0 < a.inspect < math.inf):
        ap.error('--inspect requires a positive distance in metres and a single depth capture')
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
            print('Stages ' + '  '.join(f'{k} {v:.0f} ms' for k, v in meta['stages_ms'].items()))
            print(f'Calibration {meta["calibration"][:12]}  fx {meta["intrinsics"][0]:.4f} px')
            print(depth_summary(size, second))
            if not meta['objects']:
                print('No regions passed the object filters.')
            for i, (x, y, w, h, z) in enumerate(meta['objects'], 1):
                print(f'#{i}  ({x}, {y})  {w}x{h}  {z:.4f} m')
            if a.inspect is not None:
                path = Path('hardware/inspection.png')
                path.parent.mkdir(exist_ok=True)
                inspect_depth(size, first, second, meta['objects'], a.inspect).save(path)
                print(f'Saved {path}')
            break
        save_pair(a.collect, size, first, second)


if __name__ == '__main__':
    main()
