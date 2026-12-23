#!/usr/bin/env python3
"""Map-frame truth from the LUCIO overhead camera (cam1), for score_localizer.py.

    python3 cam1_truth.py camera__world_coords_aug.csv --registration survey_to_map.yaml \\
        --out cam1_truth.csv [--odom-bag HELDOUT_BAG]

cam1 tracks the car's centroid in the survey frame (``lucio_gt``). The CSV is
the LUCIO-side extraction of ``camera/world_coords_aug``: columns ``stamp``,
``obstacles.len``, ``obstacles.0.position.x``, ``obstacles.0.position.y``. Only
rows with exactly one obstacle are used.

The survey->map transform comes from ``still_stop_fits.py --registration-out``,
i.e. from localizer-free scan fits at stickers, never from AMCL or the particle
filter output being scored. ``--registration`` also takes the ``receipt.yaml`` of
``still_stop_fits.py --protocol``, and refuses one whose verdict is not PASS.

The camera gives no heading. Where the car drives forward along a nearly
straight path, the centroid's direction of travel is the heading: the centroid
sits 0.1265 m ahead of the rear axle, so on a path of curvature k its velocity
is off the heading by about atan(0.1265 k), 0.36 deg at --max-curvature 0.05.
Each sample's heading comes from the positions within +-``--window`` s: a line
fit gives the direction (oriented from the earliest to the latest point), and
a quadratic fit of the perpendicular offsets against distance along that line
gives the curvature. Differentiating the positions twice instead is so noisy
that almost no sample passes a curvature gate. Elsewhere the yaw column is left
empty and only position is scored.

Reversing flips the travel direction by 180 deg, so ``--odom-bag`` is required:
any window in which ``odometry/local`` is not moving forward gets no heading.
``--assume-forward`` skips that check for a drive known to have no reversing.

cam1 frames are stamped when they are published, not when they are taken.
``--stamp-lag`` is that delay in seconds (stamp minus capture time, positive);
it is subtracted from every stamp before anything is matched to the bag.

The output point is the centroid: score with ``--truth-offset 0.1265``.
"""

import argparse
import csv
import math
import sys

import numpy as np
import yaml


def load_cam(path):
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            try:
                if int(float(r['obstacles.len'])) != 1:
                    continue
                rows.append((float(r['stamp']), float(r['obstacles.0.position.x']),
                             float(r['obstacles.0.position.y'])))
            except (KeyError, ValueError):
                continue
    if not rows:
        sys.exit(f'{path}: no single-obstacle rows (need stamp, obstacles.len, '
                 'obstacles.0.position.x/y)')
    a = np.array(sorted(rows))
    return a[np.concatenate([[True], np.diff(a[:, 0]) > 0])]


def load_registration(path):
    """The survey->map fit: the ``--registration-out`` YAML, or the ``fit`` block of a
    protocol receipt, which must have passed."""
    with open(path) as fh:
        reg = yaml.safe_load(fh)
    if 'fit' in reg:
        reg = reg['fit']
        if reg.get('verdict') != 'PASS':
            sys.exit(f'{path}: the survey fit did not pass (verdict {reg.get("verdict")})')
        reg['stickers'] = reg['n_fit_gated']
    return reg


def window_heading(t, x, y, half, min_speed, max_curv, min_pts=5):
    """Per-sample (yaw, curvature, ok) from a line + quadratic fit over +-half s."""
    n = len(t)
    yaw, curv = np.full(n, np.nan), np.full(n, np.nan)
    lo = np.searchsorted(t, t - half)
    hi = np.searchsorted(t, t + half, side='right')
    for i in range(n):
        a, b = lo[i], hi[i]
        if b - a < min_pts:
            continue
        px, py = x[a:b] - x[i], y[a:b] - y[i]
        # principal direction of the window's points
        cov = np.cov(np.vstack([px, py]))
        _, v = np.linalg.eigh(cov)
        d = v[:, 1]
        if d[0] * (px[-1] - px[0]) + d[1] * (py[-1] - py[0]) < 0:
            d = -d
        s_ = d[0] * px + d[1] * py
        e = -d[1] * px + d[0] * py
        span = s_.max() - s_.min()
        if span / max(t[b - 1] - t[a], 1e-9) < min_speed:
            continue
        curv[i] = abs(2.0 * np.polyfit(s_, e, 2)[0])
        yaw[i] = math.atan2(d[1], d[0])
    ok = np.isfinite(curv) & (curv <= max_curv)
    return yaw, curv, ok


def odom_vx(bag, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry

    topic = f'/{ns.strip("/")}/odometry/local'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, Odometry)
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.twist.linear.x))
    if not out:
        sys.exit(f'{bag}: no {topic}')
    return np.array(sorted(out))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cam_csv')
    ap.add_argument('--registration', required=True,
                    help='registration YAML or protocol receipt.yaml from still_stop_fits.py')
    ap.add_argument('--out', default='cam1_truth.csv')
    ap.add_argument('--odom-bag', help='held-out bag; masks reversing out of the heading')
    ap.add_argument('--assume-forward', action='store_true',
                    help='no --odom-bag: treat the whole drive as forward motion')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--window', type=float, default=0.75,
                    help='half-width of the heading/curvature fit window, s')
    ap.add_argument('--min-speed', type=float, default=0.2, help='m/s, for a heading')
    ap.add_argument('--max-curvature', type=float, default=0.05, help='1/m, for a heading')
    ap.add_argument('--stamp-lag', type=float, default=0.0,
                    help='cam1 stamp minus true capture time, s (subtracted from the stamps)')
    args = ap.parse_args()
    if not 0.0 <= args.stamp_lag < 1.0:
        ap.error('--stamp-lag is in seconds and must be in [0, 1)')
    if not args.odom_bag and not args.assume_forward:
        ap.error('--odom-bag is required to mask reversing (or pass --assume-forward)')

    reg = load_registration(args.registration)
    th, tx, ty = float(reg['theta_rad']), float(reg['tx']), float(reg['ty'])
    cam = load_cam(args.cam_csv)
    t = cam[:, 0] - args.stamp_lag
    c, s = math.cos(th), math.sin(th)
    x = c * cam[:, 1] - s * cam[:, 2] + tx
    y = s * cam[:, 1] + c * cam[:, 2] + ty

    yaw, _, ok = window_heading(t, x, y, args.window, args.min_speed, args.max_curvature)
    if args.odom_bag:
        od = odom_vx(args.odom_bag, args.ns)
        # every odom sample inside the window must be moving forward
        fwd = (od[:, 1] > 0.05).astype(float)
        cf = np.concatenate([[0.0], np.cumsum(fwd)])
        lo = np.searchsorted(od[:, 0], t - args.window)
        hi = np.searchsorted(od[:, 0], t + args.window, side='right')
        ok &= (hi > lo) & (cf[hi] - cf[lo] == hi - lo)
    yaw = np.where(ok, yaw, np.nan)

    with open(args.out, 'w') as fh:
        fh.write('t,x,y,yaw\n')
        for row in zip(t, x, y, yaw):
            fh.write(f'{row[0]:.4f},{row[1]:.5f},{row[2]:.5f},'
                     f'{"" if math.isnan(row[3]) else f"{row[3]:.5f}"}\n')
    span = t[-1] - t[0]
    print(f'{len(t)} cam1 samples over {span:.1f} s ({len(t) / max(span, 1e-9):.1f} Hz), '
          f'{int(ok.sum())} with a heading ({100 * ok.mean():.0f} %)')
    print(f'stamps moved {1000 * args.stamp_lag:.0f} ms earlier for the camera delay'
          if args.stamp_lag else 'WARNING: no --stamp-lag, positions carry the full camera delay')
    print(f'survey -> map: {math.degrees(th):+.2f} deg, ({tx:+.4f}, {ty:+.4f}) m, '
          f'registration rms {1000 * float(reg.get("rms_m", math.nan)):.0f} mm '
          f'over {reg.get("stickers", "?")} stickers')
    print(f'-> {args.out}   (centroid: score with --truth-offset 0.1265)')


if __name__ == '__main__':
    main()
