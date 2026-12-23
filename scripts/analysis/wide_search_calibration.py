#!/usr/bin/env python3
"""Evidence for the wide search's ambiguity rule (distance D, margin M).

    python3 wide_search_calibration.py --map MAP.yaml BAG [BAG ...] [--out cal.csv]

Every still window of each bag (the survey-fit stop rule: |v|, |w| < 0.02 for
>= 5 s, 1 s trimmed per end) is cut into consecutive, non-overlapping blocks of
20 scans, and each block is one pooled fit, as a stop would be. For each block:

* the wide search's winner and its competitor at several distances D
  (heading_from_scan.wide_search, run unchanged once per D);
* the coarse score profile against distance from the winner: the best
  cell-centre score over all yaws in each 5 cm annulus. Its first local minimum
  is the edge of the winner's own basin, so D must lie beyond it, or the test
  compares a peak with its own shoulder.

Per window it reports the spread of the winner's score and pose across blocks:
the noise between repeated fits of one placement. A competitor inside that
noise cannot be told apart from the winner, so M should exceed it.

The bags must not be LUSCIO lab-day bags.
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'live_runs'))
import heading_from_scan as hfs  # noqa: E402
import still_stop_fits as ssf  # noqa: E402

FINE = (0.06, 0.01, 1.5, 0.1)
EXT = (0.0842, 0.0, 0.0)


def profile(occ, pts, win, yaw_step=1.0, r_max=1.5, dr=0.05):
    best = np.full(occ.likelihood.shape, -1.0)
    for yaw in np.arange(-180.0, 180.0, yaw_step):
        best = np.maximum(best, hfs.score_grid(occ, pts, yaw, *EXT))
    best[occ.occupied] = -1.0
    rr, cc = np.indices(best.shape)
    x, y = occ.cell_to_world(rr, cc)
    d = np.hypot(x - win['x'], y - win['y'])
    return [float(best[(d >= r) & (d < r + dr)].max(initial=-1.0))
            for r in np.arange(0.0, r_max, dr)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--map', required=True)
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--dists', default='0.3,0.5,1.0')
    ap.add_argument('--n-peaks', type=int, default=20)
    ap.add_argument('--out', default='wide_search_calibration.csv')
    args = ap.parse_args()
    dists = [float(v) for v in args.dists.split(',')]
    occ = hfs.OccupancyMap(args.map, 0.10)
    print(f'map {args.map}: mask {occ.load_record["mask_sha256"][:12]}  '
          f'image {occ.load_record["image_sha256"][:12]}')
    rows = []
    for bag in args.bags:
        odom, scans, _, _ = ssf.read_bag(bag, args.ns, 'lidar/scan_filtered')
        st = np.array([s[0] for s in scans])
        for wi, (a, b) in enumerate(ssf.still_windows(odom, 0.02, 0.02, 5.0, 1.0)):
            sel = np.nonzero((st >= a) & (st <= b))[0]
            for bi in range(len(sel) // 20):
                blk = sel[20 * bi:20 * bi + 20]
                pts = np.vstack([hfs.scan_to_local(scans[i][1], 0.15, 10.0, 1) for i in blk])
                t0 = time.time()
                res = {d: hfs.wide_search(occ, pts, EXT, yaw_step=1.0, n_peaks=args.n_peaks,
                                          dist=d, margin=0.0, fine=FINE) for d in dists}
                secs = (time.time() - t0) / len(dists)
                win = res[dists[0]]['winner']
                prof = profile(occ, pts, win)
                row = {'bag': os.path.basename(os.path.normpath(bag)), 'window': wi, 'block': bi,
                       't': float(st[blk[0]] - odom[0, 0]), 'x': win['x'], 'y': win['y'],
                       'yaw_deg': win['yaw_deg'], 'score': win['score'], 'sec_per_search': secs,
                       'basin_edge_m': next((0.05 * i for i in range(1, len(prof) - 1)
                                             if prof[i] <= prof[i - 1] and prof[i] <= prof[i + 1]),
                                            None)}
                for d in dists:
                    w = res[d]
                    row[f'gap_{d:g}'] = w['gap']
                    row[f'comp_dist_{d:g}'] = w['competitor_dist_m']
                    same = math.hypot(w['winner']['x'] - win['x'], w['winner']['y'] - win['y'])
                    row[f'winner_moved_{d:g}'] = same
                row['profile'] = ' '.join(f'{v:.3f}' for v in prof)
                rows.append(row)
                print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()
                       if k != 'profile'}, flush=True)
    with open(args.out, 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    print(f'-> {args.out}')
    by = {}
    for r in rows:
        by.setdefault((r['bag'], r['window']), []).append(r)
    print('\nper window: blocks, score mean / spread, pose spread (mm, deg), min gap per D')
    for k, rs in by.items():
        sc = np.array([r['score'] for r in rs])
        xy = np.array([[r['x'], r['y']] for r in rs])
        yw = np.array([r['yaw_deg'] for r in rs])
        yw = (yw - yw[0] + 180.0) % 360.0 - 180.0      # so a spread across +-180 stays small
        print(f'  {k}: n={len(rs)} score {sc.mean():.4f} +- {sc.std():.4f} (range '
              f'{np.ptp(sc):.4f}), pose spread {1000 * np.ptp(xy, 0).max():.0f} mm '
              f'{np.ptp(yw):.2f} deg, min gap ' +
              ', '.join(f'D={d:g}: {min(r[f"gap_{d:g}"] if r[f"gap_{d:g}"] is not None else math.inf for r in rs):.4f}' for d in dists))
    return 0


if __name__ == '__main__':
    sys.exit(main())
