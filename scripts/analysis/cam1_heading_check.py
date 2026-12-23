#!/usr/bin/env python3
"""Check overhead-camera (cam1) heading against straight legs between scan-fitted stops.

    python3 cam1_heading_check.py still_stop_fits.csv cam1_truth.csv [--offset 0.1265]

The first argument is either CSV that ``still_stop_fits.py`` writes: the ``--out`` one, or
``receipt_rows.csv`` from ``--protocol``.

The held-out drive stops still on stickers, and ``still_stop_fits.py`` fits each
stop's map pose from the lidar alone (millimetre position, sub-degree yaw). When
the car drives STRAIGHT from one stop to the next, its heading along the leg is
the direction of the chord between the two fitted positions. Over a leg of a
metre or more, millimetre end points pin that direction to a small fraction of a
degree, which no odometry or localizer does. A leg counts as straight when both
stops' own fitted yaws lie within --max-stop-dev of the chord. In a protocol CSV a leg
joins consecutive placements of one drive, so none spans a placement without a gated fit.

For every straight leg this reports the error of cam1's heading (the ``yaw``
column of ``cam1_truth.py`` output) against the chord, over the samples between
the two stops that carry a heading. It also reports, at each stop, the cam1
position against the scan fit moved --offset ahead along the fitted yaw (cam1
tracks a point ahead of the rear axle), which checks position and registration.

Caveat: cam1_truth.py's survey->map registration is fitted from these same
stops, so a rotation error in it is partly absorbed here. Read the
registration's own residuals for that.

This decides whether cam1-derived heading is good enough to score localizer
yaw while moving. If it is not, score yaw only at the stops.
"""

import argparse
import csv
import math
import sys

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load_fits(path):
    """Usable stops in time order. ``drive`` and ``line`` are None outside a protocol CSV."""
    out = []
    with open(path) as fh:
        rd = csv.DictReader(fh)
        cols = rd.fieldnames or []
        protocol = 'gated' in cols
        if not protocol and 'valid' not in cols:
            sys.exit(f'{path}: neither a still_stop_fits.py --out CSV nor a receipt_rows.csv')
        ok, start, end = (('gated', 'window_start', 'window_end') if protocol else
                          ('valid', 't_start', 't_end'))
        for r in rd:
            if r[ok] not in ('1', 'True', 'true'):
                continue
            out.append({k: float(r[k]) for k in ('x', 'y', 'yaw_deg')}
                       | {'t_start': float(r[start]), 't_end': float(r[end]),
                          'stop': f'{r["drive"]}:{r["line"]}' if protocol else r['stop'],
                          'drive': r['drive'] if protocol else None,
                          'line': int(r['line']) if protocol else None,
                          'sticker': r.get('sticker', '')})
    return sorted(out, key=lambda f: f['t_start'])


def consecutive(a, b):
    """Whether the car drove from stop a straight on to stop b, as far as the CSV can tell."""
    return a['drive'] == b['drive'] and (a['line'] is None or b['line'] == a['line'] + 1)


def load_cam(path):
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            yaw = r['yaw'].strip()
            rows.append((float(r['t']), float(r['x']), float(r['y']),
                         float(yaw) if yaw not in ('', 'nan') else math.nan))
    return np.array(sorted(rows))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('fits', help='still_stop_fits.py --out CSV, or receipt_rows.csv from --protocol')
    ap.add_argument('cam', help='cam1_truth.py --out CSV (t,x,y,yaw)')
    ap.add_argument('--offset', type=float, default=0.1265,
                    help='cam1 point ahead of base_link, m (default 0.1265)')
    ap.add_argument('--min-leg', type=float, default=1.0, help='shortest leg used, m')
    ap.add_argument('--max-stop-dev', type=float, default=2.0,
                    help='deg; both stop yaws within this of the chord = straight leg')
    args = ap.parse_args()

    fits, cam = load_fits(args.fits), load_cam(args.cam)
    if len(fits) < 2:
        sys.exit('fewer than two valid stops')

    print('cam1 position at each stop, against the scan fit (+ offset along its yaw):')
    for f in fits:
        m = (cam[:, 0] >= f['t_start']) & (cam[:, 0] <= f['t_end'])
        if not m.any():
            print(f'  stop {f["stop"]:>3} sticker {f["sticker"]:>4}: no cam1 samples')
            continue
        yw = math.radians(f['yaw_deg'])
        ex = cam[m, 1].mean() - (f['x'] + args.offset * math.cos(yw))
        ey = cam[m, 2].mean() - (f['y'] + args.offset * math.sin(yw))
        print(f'  stop {f["stop"]:>3} sticker {f["sticker"]:>4}: ({1000 * ex:+.0f}, '
              f'{1000 * ey:+.0f}) mm over {int(m.sum())} samples')

    print('\nlegs between consecutive stops:')
    pooled = []
    for a, b in zip(fits, fits[1:]):
        if not consecutive(a, b):
            print(f'  stop {a["stop"]}->{b["stop"]}: not consecutive placements, skipped')
            continue
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        L = math.hypot(dx, dy)
        chord = math.atan2(dy, dx)
        dev = max(abs(math.degrees(wrap(math.radians(f['yaw_deg']) - chord))) for f in (a, b))
        tag = f'stop {a["stop"]}->{b["stop"]}: {L:.2f} m, chord {math.degrees(chord):+.2f} deg'
        if L < args.min_leg:
            print(f'  {tag}: too short, skipped')
            continue
        if dev > args.max_stop_dev:
            print(f'  {tag}: not straight (stop yaw {dev:.1f} deg off the chord), skipped')
            continue
        m = (cam[:, 0] > a['t_end']) & (cam[:, 0] < b['t_start']) & np.isfinite(cam[:, 3])
        if not m.any():
            print(f'  {tag}: straight, but no cam1 heading on it')
            continue
        e = np.degrees([wrap(y - chord) for y in cam[m, 3]])
        pooled.extend(e)
        print(f'  {tag}, stops {dev:.2f} deg off it: cam1 heading error mean {e.mean():+.2f}, '
              f'|e| mean {np.abs(e).mean():.2f}, p95 {np.percentile(np.abs(e), 95):.2f} deg '
              f'over {len(e)} samples')
    if pooled:
        p = np.abs(pooled)
        print(f'\nall straight legs: |e| mean {p.mean():.2f}, p95 {np.percentile(p, 95):.2f} deg, '
              f'bias {np.mean(pooled):+.2f} deg, n={len(p)}')
    else:
        print('\nno straight leg with cam1 heading: cam1 heading is unvalidated')


if __name__ == '__main__':
    main()
