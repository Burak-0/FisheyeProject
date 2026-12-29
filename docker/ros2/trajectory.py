"""Read a recording from pi/record.py and compare an estimated path with the tape measure."""
import csv
import json
from pathlib import Path

import numpy as np


def load(folder):
    """Reference positions in metres (x forward, y left, z up) and (meta, rgb, depth) per stop."""
    folder = Path(folder)
    with (folder / 'positions.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    reference = np.array([[float(r['forward_cm']), -float(r['right_cm']), 0.] for r in rows]) / 100
    frames = []
    for r in rows:
        with np.load(folder / r['file']) as d:
            frames.append((json.loads(str(d['meta'])), d['rgb'].tobytes(), d['depth'].tobytes()))
    return reference, frames


def length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def compare(reference, estimate):
    """Absolute trajectory error in metres. `estimate` maps a stop number to its position.

    The estimated path is moved and turned to fit the reference, but never scaled or mirrored:
    a scale error comes from the depth and must stay visible.
    """
    stops = sorted(estimate)
    if len(stops) < 3:
        raise ValueError(f'Only {len(stops)} stops have a position, need at least 3')
    ref = np.asarray(reference)[stops]
    est = np.array([estimate[i] for i in stops], float)
    a, b = est - est.mean(0), ref - ref.mean(0)
    u, _, vt = np.linalg.svd(a.T @ b)
    keep = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    fitted = a @ u @ keep @ vt + ref.mean(0)
    error = np.linalg.norm(fitted - ref, axis=1)
    both = stops[0] == 0 and stops[-1] == len(reference) - 1
    return dict(stops=len(stops), of=len(reference), fitted=dict(zip(stops, fitted)),
                rmse=float(np.sqrt((error**2).mean())), mean=float(error.mean()), max=float(error.max()),
                end=float(np.linalg.norm((fitted[-1]-fitted[0]) - (ref[-1]-ref[0]))) if both else np.nan,
                scale=length(est)/length(ref) if length(ref) else np.nan)
