#!/usr/bin/env python3
"""Score map-frame localizer runs (AMCL or particle_filter) against a truth CSV.

    python3 score_localizer.py LOC_BAG [LOC_BAG ...] --truth truth.csv \\
        --pose-topic pf/pose [--truth-offset 0.1265] [--csv runs.csv]

Each LOC_BAG is an output of ``51_localize_offline.sh``: it carries ``tf``
(map->odom from the localizer, odom->base_link from the replay), the
localizer's PoseWithCovarianceStamped (``amcl_pose`` or ``pf/pose``) and every
``initialpose`` message that was sent. Several bags (repeat runs, e.g. particle
filter seeds 0-4) are scored one by one and then summarised as mean +- sd.

The truth CSV has a header ``t,x,y,yaw``: a point in the map frame at time t
(the bag clock), and the heading in radians where it is known (leave it empty
or ``nan`` elsewhere). The point does not have to be base_link:
``--truth-offset d`` says it lies d metres ahead of base_link along the
heading. The overhead camera tracks the car's centroid, 0.1265 m ahead of the
rear axle; a scan fit at a still stop gives base_link itself (d = 0). The
localizer's pose is moved to the same point with its own heading, so the truth
never borrows anything from the filter under test.

What is reported, per run:

* position error at the truth point: mean, p95, and the share inside --bar
  (126 mm), over every composed map->base_link pose after the seed that has
  truth on both sides of it (``scored %`` says how many do)
* yaw error: mean and p95 of |error|, where the truth has a heading
* map->odom correction steps: max and p95, translation and yaw. Smoothness is
  what a controller downstream feels.
* time to converge: from the LAST initialpose message (each one re-initialises
  the filter) until the error stays inside --bar for --settle seconds
* covariance honesty, from the pose topic: the share of fixes whose error lies
  inside the filter's own 2-sigma ellipse. An honest 2-D Gaussian puts 86.5 %
  inside it (95.4 % for the 1-D yaw interval). Reported over every fix after
  the seed and again over the fixes after convergence, because a filter that
  is honest while tracking can still understate its error while pulling in.
* output rates, separately: pose-topic fixes and map->odom TF broadcasts
* CPU and RSS of the localizer process, if ``51_localize_offline.sh`` left a
  ``<bag>_cpu.csv`` beside the bag
* scan lag, if the bag carries the scan topic: each fix is paired with the
  last scan the recorder received before it, i.e. the scan the filter most
  likely scored, and the lag is (fix stamp - that scan's stamp). AMCL stamps
  its pose with the scan's stamp, so it should read ~0. A filter that stamps
  its fix with the odometry time it propagated to reads the skew between the
  two. Lag times the speed at that moment is the displacement the skew can
  explain, which is worth comparing with the position error. The pairing is
  by arrival order, so treat it as a diagnostic, not a measurement.

Differences between two filters smaller than about 10 mm are a tie at this
truth quality; the summary says so rather than ranking them.
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_map_frame import compose, read_bag, wrap, yaw_of  # noqa: E402

CHI2_2SIGMA_2D = 4.0           # Mahalanobis^2 of the 2-sigma ellipse
P_INSIDE_2D = 1 - math.exp(-2)  # 0.8647
P_INSIDE_1D = 0.9545


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def collect(bag, ns, pose_topic, scan_topic):
    """map->odom, odom->base_link, pose fixes (with xy-yaw covariance), seed times,
    and the receive times of fixes and scans with their header stamps."""
    tf_topic = f'/{ns}/tf'
    odom_topic = f'/{ns}/odometry/local'
    pose_t = f'/{ns}/{pose_topic.strip("/")}'
    seed_t = f'/{ns}/initialpose'
    scan_t = f'/{ns}/{scan_topic.strip("/")}'
    mo, ob, poses, seeds, fix_rx, scans = [], [], [], [], [], []
    for topic, msg, t in read_bag(bag, {tf_topic, odom_topic, pose_t, seed_t, scan_t}):
        if topic == tf_topic:
            for tr in msg.transforms:
                p, c = tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/')
                rec = (stamp(tr.header), tr.transform.translation.x,
                       tr.transform.translation.y, yaw_of(tr.transform.rotation))
                if (p, c) == ('map', 'odom'):
                    mo.append(rec)
                elif (p, c) == ('odom', 'base_link'):
                    ob.append(rec)
        elif topic == odom_topic:
            p = msg.pose.pose
            ob.append((stamp(msg.header), p.position.x, p.position.y, yaw_of(p.orientation)))
        elif topic == pose_t:
            p = msg.pose.pose
            c = np.asarray(msg.pose.covariance).reshape(6, 6)
            poses.append((stamp(msg.header), p.position.x, p.position.y, yaw_of(p.orientation),
                          c[0, 0], c[0, 1], c[1, 1], c[0, 5], c[1, 5], c[5, 5]))
            fix_rx.append((t * 1e-9, stamp(msg.header)))
        elif topic == scan_t:
            scans.append((t * 1e-9, stamp(msg.header)))
        elif topic == seed_t:
            # The seed is stamped 0 ("latest" to tf2), so its receive time is the
            # only clock it carries. The recorder runs on sim time.
            seeds.append(t * 1e-9)
    dedup = {round(r[0], 6): r for r in ob}
    ob = [dedup[k] for k in sorted(dedup)]
    mo.sort()
    poses.sort()
    return (np.array(mo), np.array(ob), np.array(poses), sorted(seeds),
            np.array(sorted(fix_rx)), np.array(sorted(scans)))


def scan_lag(fix_rx, scans, ob, t0):
    """Per fix after t0: (fix stamp - stamp of the last scan received before it),
    and that lag times the odometry speed at the fix stamp."""
    if len(fix_rx) == 0 or len(scans) == 0:
        return None, None
    f = fix_rx[fix_rx[:, 1] >= t0]
    k = np.searchsorted(scans[:, 0], f[:, 0], side='right') - 1
    ok = k >= 0
    lag = f[ok, 1] - scans[k[ok], 1]
    if len(ob) > 2:
        v = np.hypot(np.diff(ob[:, 1]), np.diff(ob[:, 2])) / np.maximum(np.diff(ob[:, 0]), 1e-6)
        speed = np.interp(f[ok, 1], ob[1:, 0], v)
    else:
        speed = np.zeros_like(lag)
    return lag, np.abs(lag) * speed


def load_truth(path):
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            yaw = r.get('yaw', '').strip()
            rows.append((float(r['t']), float(r['x']), float(r['y']),
                         float(yaw) if yaw not in ('', 'nan', 'NaN') else math.nan))
    if not rows:
        sys.exit(f'no rows in {path}')
    return np.array(sorted(rows))


def truth_at(truth, t, max_gap):
    """Truth (x, y, yaw) at times t, interpolated between the two samples around t.

    NaN unless both of them lie within max_gap (or t is itself a sample time), so
    nothing is interpolated across a gap in the truth."""
    out = np.full((len(t), 3), np.nan)
    tt = truth[:, 0]
    j = np.searchsorted(tt, t)
    j0, j1 = np.clip(j - 1, 0, len(tt) - 1), np.clip(j, 0, len(tt) - 1)
    j0 = np.where(np.abs(tt[j1] - t) < 1e-6, j1, j0)
    j1 = np.where(np.abs(tt[j0] - t) < 1e-6, j0, j1)
    ok = np.maximum(np.abs(tt[j0] - t), np.abs(tt[j1] - t)) <= max_gap
    ok &= (tt[j0] <= t + 1e-6) & (tt[j1] >= t - 1e-6)      # nothing beyond either end
    # heading: only where both bracketing samples carry one, interpolated on the
    # short arc between them
    have = np.isfinite(truth[j0, 3]) & np.isfinite(truth[j1, 3])
    yk = ok & have
    span = tt[j1] - tt[j0]
    f = np.where(span > 0, (t - tt[j0]) / np.where(span > 0, span, 1), 0.0)
    for k in (1, 2):
        out[ok, k - 1] = (truth[j0, k] + f * (truth[j1, k] - truth[j0, k]))[ok]
    dy = np.arctan2(np.sin(truth[j1, 3] - truth[j0, 3]), np.cos(truth[j1, 3] - truth[j0, 3]))
    yi = truth[j0, 3] + f * dy
    out[yk, 2] = np.arctan2(np.sin(yi[yk]), np.cos(yi[yk]))
    return out


def offset_point(x, y, yaw, d):
    return x + d * np.cos(yaw), y + d * np.sin(yaw)


def converge_time(t, e, t0, bar, settle, max_gap):
    """Seconds from t0 until e stays below bar for `settle` s; None if never.

    The `settle` s must be covered: scored samples no more than max_gap apart, up
    to one at or past the end."""
    start = None        # of the current unbroken stretch of good, gap-free samples
    for i in range(len(t)):
        if start is not None and t[i] - t[i - 1] > max_gap:
            start = None
        if start is not None and t[i] > t[start] + settle + 1e-6:
            return max(0.0, t[start] - t0)
        if not e[i] < bar:
            start = None
        elif start is None:
            start = i
        if start is not None and t[i] >= t[start] + settle - 1e-6:
            return max(0.0, t[start] - t0)
    return None


def inside_2sigma(err, cov):
    """Whether err lies in cov's 2-sigma ellipse. A covariance that is not positive
    definite (singular, indefinite, not finite) describes no ellipse: None."""
    if not np.isfinite(cov).all() or np.linalg.eigvalsh(cov)[0] <= 0:
        return None
    return bool(err @ np.linalg.solve(cov, err) <= CHI2_2SIGMA_2D)


def score_run(bag, args, truth):
    mo, ob, poses, seeds, fix_rx, scans = collect(bag, args.ns, args.pose_topic, args.scan_topic)
    r = {'run': os.path.basename(bag.rstrip('/'))}
    if len(mo) == 0 or len(ob) == 0:
        print(f'{r["run"]}: no map->odom or no odom->base_link -- not scored', file=sys.stderr)
        return None
    if seeds:
        t0 = seeds[-1]
        r['seeds'] = len(seeds)
    else:
        t0 = mo[0, 0]
        r['seeds'] = 0
        print(f'{r["run"]}: WARNING no initialpose recorded; clock starts at the first '
              'map->odom', file=sys.stderr)

    path = compose(mo, ob)
    path = path[path[:, 0] >= t0]
    tr = truth_at(truth, path[:, 0], args.max_gap)
    px, py = offset_point(path[:, 1], path[:, 2], path[:, 3], args.truth_offset)
    m = np.isfinite(tr[:, 0])
    if m.sum() < 10:
        print(f'{r["run"]}: only {m.sum()} poses overlap the truth -- not scored', file=sys.stderr)
        return None
    e = np.hypot(px[m] - tr[m, 0], py[m] - tr[m, 1])
    r['n'] = int(m.sum())
    r['scored_pct'] = 100 * m.mean()
    r['pos_mean_mm'] = 1000 * e.mean()
    r['pos_p95_mm'] = 1000 * np.percentile(e, 95)
    r['inside_bar_pct'] = 100 * (e < args.bar).mean()
    my = m & np.isfinite(tr[:, 2])
    if my.sum():
        ey = np.abs([wrap(a - b) for a, b in zip(path[my, 3], tr[my, 2])])
        r['yaw_mean_deg'] = math.degrees(ey.mean())
        r['yaw_p95_deg'] = math.degrees(np.percentile(ey, 95))
        r['n_yaw'] = int(my.sum())
    c = converge_time(path[m, 0], e, t0, args.bar, args.settle, 2 * args.max_gap)
    r['converge_s'] = c if c is not None else math.nan

    mo_s = mo[mo[:, 0] >= t0]
    if len(mo_s) > 1:
        step = np.hypot(np.diff(mo_s[:, 1]), np.diff(mo_s[:, 2]))
        ystep = np.abs([wrap(b - a) for a, b in zip(mo_s[:-1, 3], mo_s[1:, 3])])
        r['step_max_mm'] = 1000 * step.max()
        r['step_p95_mm'] = 1000 * np.percentile(step, 95)
        r['ystep_max_deg'] = math.degrees(ystep.max())
        r['tf_hz'] = (len(mo_s) - 1) / max(mo_s[-1, 0] - mo_s[0, 0], 1e-9)

    ps = poses[poses[:, 0] >= t0] if len(poses) else poses
    if len(ps) > 1:
        r['fix_hz'] = (len(ps) - 1) / max(ps[-1, 0] - ps[0, 0], 1e-9)
        tp = truth_at(truth, ps[:, 0], args.max_gap)
        k = np.isfinite(tp[:, 0])
        inside, inside_y, after, bad_cov = [], [], [], 0
        d = args.truth_offset
        t_conv = t0 + r['converge_s'] if math.isfinite(r['converge_s']) else math.inf
        for row, tru in zip(ps[k], tp[k]):
            _, x, y, yaw, cxx, cxy, cyy, cxa, cya, caa = row
            sig = np.array([[cxx, cxy, cxa], [cxy, cyy, cya], [cxa, cya, caa]])
            jac = np.array([[1, 0, -d * math.sin(yaw)], [0, 1, d * math.cos(yaw)]])
            s2 = jac @ sig @ jac.T
            ev = np.array(offset_point(x, y, yaw, d)) - tru[:2]
            hit = inside_2sigma(ev, s2)
            bad_cov += hit is None
            inside.append(bool(hit))       # an invalid covariance is not an honest one
            after.append(row[0] >= t_conv)
            if math.isfinite(tru[2]):
                inside_y.append(caa > 0 and abs(wrap(yaw - tru[2])) <= 2 * math.sqrt(caa))
        if inside:
            r['cov_xy_pct'] = 100 * np.mean(inside)
            r['n_fix_scored'] = len(inside)
            if bad_cov:
                print(f'{r["run"]}: WARNING {bad_cov} of {len(inside)} fixes have an invalid xy '
                      'covariance; they count as outside 2 sigma', file=sys.stderr)
            a = np.array(after)
            if a.any():
                r['cov_xy_conv_pct'] = 100 * np.array(inside)[a].mean()
        if inside_y:
            r['cov_yaw_pct'] = 100 * np.mean(inside_y)

    lag, disp = scan_lag(fix_rx, scans, ob, t0)
    if lag is not None and len(lag):
        r['lag_med_ms'] = 1000 * float(np.median(lag))
        r['lag_p95_ms'] = 1000 * float(np.percentile(np.abs(lag), 95))
        r['lag_disp_p95_mm'] = 1000 * float(np.percentile(disp, 95))

    cpu = bag.rstrip('/') + '_cpu.csv'
    if os.path.exists(cpu):
        a = np.genfromtxt(cpu, delimiter=',', names=True)
        if a.size:
            a = np.atleast_1d(a)
            r['cpu_mean_pct'] = float(np.nanmean(a['cpu_pct']))
            r['cpu_max_pct'] = float(np.nanmax(a['cpu_pct']))
            r['rss_max_mb'] = float(np.nanmax(a['rss_mb']))
    return r


COLS = [('scored_pct', 'scored %', 1),
        ('pos_mean_mm', 'pos mean mm', 1), ('pos_p95_mm', 'pos p95 mm', 1),
        ('inside_bar_pct', '<bar %', 1), ('yaw_mean_deg', 'yaw mean deg', 2),
        ('yaw_p95_deg', 'yaw p95 deg', 2), ('step_max_mm', 'step max mm', 1),
        ('step_p95_mm', 'step p95 mm', 1), ('ystep_max_deg', 'ystep max deg', 2),
        ('converge_s', 'converge s', 1), ('cov_xy_pct', '2sig xy %', 1), ('cov_xy_conv_pct', '..converged %', 1),
        ('cov_yaw_pct', '2sig yaw %', 1), ('fix_hz', 'fix Hz', 1), ('tf_hz', 'TF Hz', 1),
        ('lag_med_ms', 'lag med ms', 1), ('lag_p95_ms', '|lag| p95 ms', 1),
        ('lag_disp_p95_mm', 'lag*v p95 mm', 1),
        ('cpu_mean_pct', 'CPU mean %', 0), ('cpu_max_pct', 'CPU max %', 0),
        ('rss_max_mb', 'RSS max MB', 0)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', help='localization output bags (one per run)')
    ap.add_argument('--truth', required=True, help='CSV t,x,y,yaw in the map frame')
    ap.add_argument('--pose-topic', required=True,
                    help='the localizer\'s PoseWithCovarianceStamped: amcl_pose or pf/pose')
    ap.add_argument('--ns', default=os.environ.get('NS', 'gosling1'))
    ap.add_argument('--scan-topic', default='lidar/scan_filtered',
                    help='for the scan-lag diagnostic (skipped if absent from the bag)')
    ap.add_argument('--truth-offset', type=float, default=0.0,
                    help='the truth point lies this far ahead of base_link, m '
                         '(overhead-camera centroid: 0.1265; scan fit: 0)')
    ap.add_argument('--bar', type=float, default=0.126, help='position bar, m (default 0.126)')
    ap.add_argument('--settle', type=float, default=2.0,
                    help='seconds inside --bar that count as converged (default 2)')
    ap.add_argument('--max-gap', type=float, default=0.15,
                    help='use truth only where the samples before and after are both within '
                         'this many seconds')
    ap.add_argument('--csv', help='append one row per run to this CSV')
    args = ap.parse_args()

    truth = load_truth(args.truth)
    print(f'truth: {len(truth)} samples, {np.isfinite(truth[:, 3]).sum()} with a heading; '
          f'point {args.truth_offset:.4f} m ahead of base_link')
    runs = [r for r in (score_run(b, args, truth) for b in args.bags) if r]
    if not runs:
        sys.exit('nothing scored')

    print(f'{"run":>14} ' + ' '.join(f'{r["run"][-9:]:>9}' for r in runs) + '   | mean +- sd  [min..max]')
    for key, label, prec in COLS:
        if not any(key in r for r in runs):
            continue
        vals = [r.get(key, math.nan) for r in runs]
        cells = ' '.join(f'{v:9.{prec}f}' for v in vals)
        arr = np.array(vals, float)
        fin = arr[np.isfinite(arr)]
        summ = (f'{fin.mean():9.{prec}f} +- {fin.std(ddof=1) if len(fin) > 1 else 0:.{prec}f}'
                f'  [{fin.min():.{prec}f}..{fin.max():.{prec}f}]') if len(fin) else '        -'
        print(f'{label:>14} {cells}   | {summ}')
    print(f'\n{len(runs)} run(s). Seeds recorded per run: '
          + ', '.join(str(r['seeds']) for r in runs)
          + f'. Honest 2-sigma coverage: {100 * P_INSIDE_2D:.1f} % (xy), '
          f'{100 * P_INSIDE_1D:.1f} % (yaw).')
    nan_conv = [r['run'] for r in runs if not math.isfinite(r['converge_s'])]
    if nan_conv:
        print(f'never converged (inside {1000 * args.bar:.0f} mm for {args.settle:g} s): '
              + ', '.join(nan_conv))
    print('Position differences under ~10 mm between filters are a tie at this truth quality.')

    if args.csv:
        keys = ['run', 'n', 'seeds'] + [k for k, _, _ in COLS]
        fields = ['pose_topic'] + keys
        new = not os.path.exists(args.csv)
        if not new:
            with open(args.csv, newline='') as fh:
                if next(csv.reader(fh), None) != fields:
                    sys.exit(f'{args.csv} has other columns, so nothing was appended; use a new file')
        with open(args.csv, 'a', newline='') as fh:
            wr = csv.DictWriter(fh, fieldnames=fields, extrasaction='ignore')
            if new:
                wr.writeheader()
            for r in runs:
                wr.writerow({'pose_topic': args.pose_topic, **r})


if __name__ == '__main__':
    main()
