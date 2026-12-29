#!/usr/bin/env python3
"""Measure depth accuracy and frame rate from the laptop. Every shot is added to a CSV file.

  python3 pi/measure.py --host PI_B --distance 1.00 --shots 5 --label 640-112
  python3 pi/measure.py --summary

Put a flat textured target in the image centre, parallel to the cameras. --distance is measured
along the viewing direction from the lower lens. Leave it out to measure only the speed.
"""
import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
from statistics import mean, median, stdev
import time

from client import centre_patch, depths
from transport import capture

FIELDS = ['time', 'label', 'distance_m', 'width', 'height', 'replay', 'total_s', 'compute_ms',
          'upper_ms', 'rectify_ms', 'match_ms', 'depth_ms', 'detect_ms', 'skew_ms', 'valid',
          'centre_valid', 'median_m', 'error']


def read_depth(meta, raw):
    """Share of valid pixels, the same for the centre patch, and the centre median."""
    w, h = meta['width'], meta['height']
    depth = depths(raw)
    x, y, side = centre_patch((w, h))
    centre = [z for row in range(y, y+side)
              for z in depth[row*w+x:row*w+x+side] if 0 < z < math.inf]
    return dict(valid=sum(0 < z < math.inf for z in depth)/(w*h),
                centre_valid=len(centre)/side**2, median_m=median(centre) if centre else '')


def shoot(a):
    row = dict.fromkeys(FIELDS, '')
    row.update(time=datetime.now().isoformat(timespec='seconds'), label=a.label,
               distance_m='' if a.distance is None else a.distance)
    start = time.monotonic()
    try:
        meta, _, raw = capture(a.host, a.port, 'rgbd', a.lead_ms)
    except (OSError, ValueError) as exc:
        row.update(total_s=time.monotonic()-start, error=str(exc))
        return row
    row.update(total_s=time.monotonic()-start, width=meta['width'], height=meta['height'],
               replay=int(meta['replay']), compute_ms=meta['compute_ms'],
               skew_ms=meta['skew_ns']/1e6, **read_depth(meta, raw),
               **{f'{k}_ms': v for k, v in meta['stages_ms'].items()})
    return row


def groups(rows, *keys):
    found = {}
    for r in rows:
        found.setdefault(tuple(r[k] for k in keys), []).append(r)
    return sorted(found.items())


def accuracy(rows):
    """One entry per label and reference distance, in metres."""
    result = []
    rows = [dict(r, distance_m=float(r['distance_m'])) for r in rows
            if r['distance_m'] and not r['error']]
    for (label, distance), shots in groups(rows, 'label', 'distance_m'):
        z = [float(r['median_m']) for r in shots if r['median_m']]
        result.append(dict(
            label=label, distance=distance, shots=len(z), no_depth=len(shots)-len(z),
            centre_valid=mean(float(r['centre_valid']) for r in shots),
            mean=mean(z) if z else math.nan, bias=mean(z)-distance if z else math.nan,
            mae=mean(abs(v-distance) for v in z) if z else math.nan,
            std=stdev(z) if len(z) > 1 else math.nan))
    return result


def speed(rows):
    """Frames per second with one request after another. Failed requests cost time too."""
    result = []
    for (label,), shots in groups(rows, 'label'):
        good = [r for r in shots if not r['error']]
        # Saved pictures run on the laptop. Never mix them with the speed of the boards.
        for replay in sorted({r['replay'] for r in good}) or ['0']:
            part = [r for r in good if r['replay'] == replay]
            failed = [r for r in shots if r['error']] if replay == '0' else []
            total = sum(float(r['total_s']) for r in part + failed)
            average = lambda key: mean(float(r[key]) for r in part) if part else math.nan
            result.append(dict(
                label=label, replay=replay == '1', frames=len(part), failed=len(failed),
                fps=len(part)/total, total=average('total_s'),
                compute=average('compute_ms')/1000, skew=average('skew_ms'),
                **{k: average(f'{k}_ms')/1000 for k in ('upper', 'match', 'detect')}))
    return result


def summary(rows):
    print('label         distance  shots  no depth  valid centre  mean      bias       MAE       std')
    for r in accuracy(rows):
        print(f'{r["label"]:<12}  {r["distance"]:5.2f} m  {r["shots"]:5}  {r["no_depth"]:8}  '
              f'{r["centre_valid"]:12.1%}  {r["mean"]:6.3f} m  {r["bias"]*100:+6.2f} cm  '
              f'{r["mae"]*100:5.2f} cm  {r["std"]*100:5.2f} cm')
    print('\nlabel         frames  failed  FPS    request  wait upper  lower Pi  matching  detection  skew')
    for r in speed(rows):
        print(f'{r["label"]:<12}  {r["frames"]:6}  {r["failed"]:6}  {r["fps"]:.3f}  {r["total"]:5.2f} s  '
              f'{r["upper"]:8.2f} s  {r["compute"]:6.2f} s  {r["match"]:6.2f} s  {r["detect"]:7.2f} s  '
              f'{r["skew"]:.1f} ms' + ('  replay, not the Pi speed' if r['replay'] else ''))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='127.0.0.1', help='bottom Pi address')
    ap.add_argument('--port', type=int, default=5602)
    ap.add_argument('--lead-ms', type=int, default=300)
    ap.add_argument('--distance', type=float, metavar='METRES', help='tape distance to the target')
    ap.add_argument('--shots', type=int, default=5)
    ap.add_argument('--label', default='default', help='name of the settings, for example 640-48')
    ap.add_argument('--log', type=Path, default=Path('hardware/measurements/depth.csv'))
    ap.add_argument('--summary', action='store_true', help='only print the tables')
    a = ap.parse_args()
    if a.shots < 1 or a.distance is not None and not 0 < a.distance < math.inf:
        ap.error('--shots and --distance must be positive')
    if not a.summary:
        a.log.parent.mkdir(parents=True, exist_ok=True)
        new = not a.log.exists()
        with a.log.open('a', newline='') as f:
            log = csv.DictWriter(f, FIELDS)
            if new:
                log.writeheader()
            for i in range(1, a.shots+1):
                row = shoot(a)
                log.writerow(row)
                f.flush()
                z = row['median_m']
                print(f'{i}/{a.shots}  {row["total_s"]:.2f} s  ' + (row['error'] or (
                    f'{z:.4f} m' if z else 'no valid depth in the centre')), flush=True)
    if not a.log.exists():
        ap.error(f'{a.log} does not exist')
    with a.log.open(newline='') as f:
        summary(list(csv.DictReader(f)))


if __name__ == '__main__':
    main()
