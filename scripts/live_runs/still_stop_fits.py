#!/usr/bin/env python3
"""Localizer-free map poses at every still stop of a driven bag, and the
survey->map registration they imply.

    python3 still_stop_fits.py BAG --map new_map.yaml --start X,Y,YAW_DEG \\
        [--stops stops.csv] [--out fits.csv] [--truth-out stops_truth.csv] \\
        [--registration-out survey_to_map.yaml]

A still stop is a stretch where ``odometry/local`` reports |v| and |w| under
--still-v / --still-w for at least --min-still seconds. At each one, the scans
recorded during the stop are matched against the map exactly as
``heading_from_scan.py`` does it (same likelihood field, same extrinsic), with
a coarse then a fine grid search.

Nothing from AMCL or the particle filter is used. The search starts from a
dead-reckoned prior: --start is the car's map pose during the FIRST stop (the
start on sticker 51, from a wide ``heading_from_scan.py --bag`` run), carried to
later stops with ``odometry/local`` alone. The search window (--xy-range,
--yaw-range) has to cover that odometry's drift; widen it if the best fit sits
on its edge, which the output flags.

``--stops`` names the sticker under each stop. CSV header
``sticker,survey_x,survey_y,time``: the survey position of the sticker (the
rear axle is placed on it) and roughly when the car stood there, as local
``HH:MM:SS`` or epoch seconds. Each row is matched to the still stop that
contains that time, or else the nearest one within --match-tol seconds. With
two or more matched stops whose fit passes --min-score, the rigid
survey->map transform is fitted and its residuals printed. Repeated stops on
one sticker (sticker 51 at the start and the end) also give a loop-closure
check: their fits should agree to within the scan-fit noise.

``--truth-out`` writes the valid fits as a truth CSV for
``score_localizer.py`` (``t,x,y,yaw`` at 10 Hz across each stop, base_link, so
``--truth-offset 0``). That is the fallback truth when no overhead camera ran.

A fit scoring below --min-score (0.85) is a failed measurement, not a pose.
"""

import argparse
import csv
import datetime as dt
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from heading_from_scan import OccupancyMap, scan_to_local, score_pose  # noqa: E402


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(bag, ns, scan_topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    p = f'/{ns.strip("/")}'
    odom_t, scan_t = f'{p}/odometry/local', f'{p}/{scan_topic.strip("/")}'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    have = {m.name for m in r.get_all_topics_and_types()}
    for t in (odom_t, scan_t):
        if t not in have:
            sys.exit(f'{bag}: no {t}')
    r.set_filter(rosbag2_py.StorageFilter(topics=[odom_t, scan_t]))
    odom, scans = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == odom_t:
            m = deserialize_message(data, Odometry)
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            tw = m.twist.twist
            odom.append((s, m.pose.pose.position.x, m.pose.pose.position.y,
                         yaw_q(m.pose.pose.orientation), tw.linear.x, tw.angular.z))
        else:
            m = deserialize_message(data, LaserScan)
            scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))
    odom = np.array(sorted(odom))
    return odom, scans


def still_windows(odom, v, w, min_len, trim):
    still = (np.abs(odom[:, 4]) < v) & (np.abs(odom[:, 5]) < w)
    out, i, n = [], 0, len(odom)
    while i < n:
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and still[j + 1]:
            j += 1
        if odom[j, 0] - odom[i, 0] >= min_len:
            out.append((odom[i, 0] + trim, odom[j, 0] - trim))
        i = j + 1
    return out


def odom_at(odom, t):
    k = int(np.clip(np.searchsorted(odom[:, 0], t), 0, len(odom) - 1))
    return odom[k, 1:4]


def compose(a, b):
    """a (+) b for 2-D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def search(occ, pts, x0, y0, yaw0, xy_range, xy_step, yaw_range, yaw_step, ext):
    best = (-1.0, x0, y0, yaw0)
    offs = np.arange(-xy_range, xy_range + 1e-9, xy_step)
    for yaw in np.arange(yaw0 - yaw_range, yaw0 + yaw_range + 1e-9, yaw_step):
        for dx in offs:
            for dy in offs:
                s = score_pose(occ, pts, x0 + dx, y0 + dy, yaw, *ext)
                if s > best[0]:
                    best = (s, x0 + dx, y0 + dy, yaw)
    return best


def parse_time(text, day):
    text = text.strip()
    try:
        return float(text)
    except ValueError:
        h, m, s = (int(v) for v in text.split(':'))
        local = dt.datetime.combine(day, dt.time(h, m, s)).astimezone()
        return local.timestamp()


def sha256(path):
    """Identifies the exact map file a registration was fitted against."""
    import hashlib
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def fit_rigid(src, dst):
    """dst ~= R(th) src + t (least squares); returns th, t, residuals."""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src - ms, dst - md
    th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = md - rot @ ms
    return th, t, dst - (src @ rot.T + t)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--map', required=True)
    ap.add_argument('--start', required=True,
                    help='X,Y,YAW_DEG: map pose of base_link during the first still stop')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--scan-topic', default='lidar/scan_filtered')
    ap.add_argument('--stops', help='CSV sticker,survey_x,survey_y,time')
    ap.add_argument('--out', default='still_stop_fits.csv')
    ap.add_argument('--truth-out', help='write valid fits as a score_localizer.py truth CSV')
    ap.add_argument('--registration-out', help='write the survey->map transform (YAML)')
    ap.add_argument('--min-still', type=float, default=6.0, help='seconds (default 6)')
    ap.add_argument('--trim', type=float, default=1.0, help='seconds dropped at each end')
    ap.add_argument('--still-v', type=float, default=0.02, help='m/s')
    ap.add_argument('--still-w', type=float, default=0.02, help='rad/s')
    ap.add_argument('--scans', type=int, default=20, help='scans per stop')
    ap.add_argument('--xy-range', type=float, default=0.40, help='coarse +- m around the prior')
    ap.add_argument('--yaw-range', type=float, default=12.0, help='coarse +- deg')
    ap.add_argument('--min-score', type=float, default=0.85)
    ap.add_argument('--match-tol', type=float, default=30.0, help='seconds')
    ap.add_argument('--lidar-dx', type=float, default=0.084)
    ap.add_argument('--lidar-dy', type=float, default=0.0)
    ap.add_argument('--lidar-yaw', type=float, default=0.0)
    ap.add_argument('--sigma-hit', type=float, default=0.10)
    ap.add_argument('--range-min', type=float, default=0.15)
    ap.add_argument('--range-max', type=float, default=10.0)
    args = ap.parse_args()

    sx, sy, syaw = (float(v) for v in args.start.split(','))
    start = np.array([sx, sy, math.radians(syaw)])
    ext = (args.lidar_dx, args.lidar_dy, args.lidar_yaw)
    occ = OccupancyMap(args.map, args.sigma_hit)
    odom, scans = read_bag(args.bag, args.ns, args.scan_topic)
    wins = still_windows(odom, args.still_v, args.still_w, args.min_still, args.trim)
    if not wins:
        sys.exit('no still stop found; check --still-v/--still-w/--min-still')
    print(f'{len(odom)} odometry samples, {len(scans)} scans, {len(wins)} still stops '
          f'(>= {args.min_still:g} s)')

    # map pose = start (+) (odom at stop 1)^-1 (+) odom at this stop
    anchor = compose(start, inverse(odom_at(odom, 0.5 * (wins[0][0] + wins[0][1]))))
    scan_t = np.array([s[0] for s in scans])
    fits = []
    for k, (a, b) in enumerate(wins):
        prior = compose(anchor, odom_at(odom, 0.5 * (a + b)))
        sel = np.nonzero((scan_t >= a) & (scan_t <= b))[0][:args.scans]
        if len(sel) == 0:
            print(f'stop {k}: no scans', file=sys.stderr)
            continue
        pts = np.vstack([scan_to_local(scans[i][1], args.range_min, args.range_max, 1)
                         for i in sel])
        coarse_pts = pts[::4]
        yaw0 = math.degrees(prior[2])
        s, x, y, yw = search(occ, coarse_pts, prior[0], prior[1], yaw0,
                             args.xy_range, 0.05, args.yaw_range, 1.0, ext)
        s, x, y, yw = search(occ, pts, x, y, yw, 0.06, 0.01, 1.5, 0.1, ext)
        edge = (abs(x - prior[0]) > args.xy_range - 0.05 or abs(y - prior[1]) > args.xy_range - 0.05
                or abs(yw - yaw0) > args.yaw_range - 1.0)
        fits.append({'stop': k, 't_start': a, 't_end': b, 'n_scans': len(sel),
                     'prior_x': prior[0], 'prior_y': prior[1], 'prior_yaw_deg': yaw0,
                     'x': x, 'y': y, 'yaw_deg': (yw + 180) % 360 - 180, 'score': s,
                     'valid': int(s >= args.min_score and not edge), 'edge': int(edge)})

    if args.stops:
        day = dt.datetime.fromtimestamp(odom[0, 0]).date()
        with open(args.stops) as fh:
            rows = list(csv.DictReader(fh))
        for r in rows:
            t = parse_time(r['time'], day)
            cand = [f for f in fits if f['t_start'] - 1 <= t <= f['t_end'] + 1]
            if not cand:
                near = min(fits, key=lambda f: min(abs(f['t_start'] - t), abs(f['t_end'] - t)))
                gap = min(abs(near['t_start'] - t), abs(near['t_end'] - t))
                cand = [near] if gap <= args.match_tol else []
            if not cand:
                print(f'sticker {r["sticker"]} at {r["time"]}: no still stop within '
                      f'{args.match_tol:g} s', file=sys.stderr)
                continue
            f = cand[0]
            if 'sticker' in f:
                print(f'stop {f["stop"]} matched twice ({f["sticker"]}, {r["sticker"]}); '
                      'keeping the first', file=sys.stderr)
                continue
            f.update(sticker=r['sticker'], survey_x=float(r['survey_x']),
                     survey_y=float(r['survey_y']))

    t0 = odom[0, 0]
    print(f'\n{"stop":>4} {"t":>7} {"dur":>5} {"prior x,y,yaw":>24} {"fit x,y,yaw":>24} '
          f'{"score":>6} {"moved":>6} sticker')
    for f in fits:
        moved = math.hypot(f['x'] - f['prior_x'], f['y'] - f['prior_y'])
        flag = '' if f['valid'] else (' EDGE' if f['edge'] else ' LOW')
        print(f'{f["stop"]:4d} {f["t_start"] - t0:7.1f} {f["t_end"] - f["t_start"]:5.1f} '
              f'{f["prior_x"]:+7.3f},{f["prior_y"]:+7.3f},{f["prior_yaw_deg"]:+7.1f} '
              f'{f["x"]:+7.3f},{f["y"]:+7.3f},{f["yaw_deg"]:+7.2f} {f["score"]:6.3f} '
              f'{moved:6.3f} {f.get("sticker", "")}{flag}')

    keys = ['stop', 't_start', 't_end', 'n_scans', 'prior_x', 'prior_y', 'prior_yaw_deg',
            'x', 'y', 'yaw_deg', 'score', 'valid', 'edge', 'sticker', 'survey_x', 'survey_y']
    with open(args.out, 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        wr.writerows(fits)
    print(f'\n-> {args.out}')

    good = [f for f in fits if f['valid'] and 'sticker' in f]
    by_sticker = {}
    for f in good:
        by_sticker.setdefault(f['sticker'], []).append(f)
    for sid, fs in by_sticker.items():
        if len(fs) > 1:
            dxy = max(math.hypot(a['x'] - b['x'], a['y'] - b['y']) for a in fs for b in fs)
            dyw = max(abs((a['yaw_deg'] - b['yaw_deg'] + 180) % 360 - 180) for a in fs for b in fs)
            print(f'loop closure on sticker {sid}: {len(fs)} stops agree to {1000 * dxy:.0f} mm, '
                  f'{dyw:.2f} deg')

    if len({f['sticker'] for f in good}) >= 2:
        src = np.array([[f['survey_x'], f['survey_y']] for f in good])
        dst = np.array([[f['x'], f['y']] for f in good])
        th, t, res = fit_rigid(src, dst)
        rms = float(np.sqrt((res ** 2).sum(1).mean()))
        print(f'\nsurvey -> map: rotate {math.degrees(th):+.2f} deg, translate '
              f'({t[0]:+.4f}, {t[1]:+.4f}) m, {len(good)} stops on '
              f'{len(by_sticker)} stickers, residual rms {1000 * rms:.0f} mm')
        for f, e in zip(good, res):
            print(f'  sticker {f["sticker"]:>4} stop {f["stop"]}: residual '
                  f'({1000 * e[0]:+.0f}, {1000 * e[1]:+.0f}) mm')
        if len(by_sticker) == 2:
            print('  only two stickers: the fit has no redundancy, so the residuals measure '
                  'nothing but the placement scatter within each sticker')
        if args.registration_out:
            mapy = yaml.safe_load(open(args.map))
            img = mapy['image']
            img = img if os.path.isabs(img) else os.path.join(os.path.dirname(args.map), img)
            with open(args.registration_out, 'w') as fh:
                yaml.safe_dump({'theta_rad': float(th), 'theta_deg': math.degrees(th),
                                'tx': float(t[0]), 'ty': float(t[1]),
                                'stops': len(good), 'stickers': len(by_sticker),
                                'sticker_ids': sorted(str(k) for k in by_sticker),
                                'rms_m': rms, 'map': os.path.abspath(args.map),
                                'map_sha256': sha256(args.map),
                                'map_image': os.path.abspath(img), 'map_image_sha256': sha256(img),
                                'map_resolution': float(mapy['resolution']),
                                'map_origin': [float(v) for v in mapy['origin']],
                                'bag': os.path.abspath(args.bag),
                                'stops_csv': os.path.abspath(args.stops),
                                'start': args.start,
                                # what the fit can have seen: this script reads only these
                                # two topics, so no localizer pose enters it
                                'topics_read': [f'/{args.ns.strip("/")}/odometry/local',
                                                f'/{args.ns.strip("/")}/{args.scan_topic.strip("/")}'],
                                'pose_source': 'scan-to-map fits at still stops; prior dead-'
                                               'reckoned from --start on odometry/local'},
                               fh, sort_keys=False)
            print(f'-> {args.registration_out}')
    elif args.stops:
        print('\nfewer than two stickers with a valid fit: no registration')

    if args.truth_out:
        with open(args.truth_out, 'w') as fh:
            fh.write('t,x,y,yaw\n')
            for f in fits:
                if f['valid']:
                    for t in np.arange(f['t_start'], f['t_end'], 0.1):
                        fh.write(f'{t:.3f},{f["x"]:.4f},{f["y"]:.4f},'
                                 f'{math.radians(f["yaw_deg"]):.5f}\n')
        print(f'-> {args.truth_out} (base_link; score with --truth-offset 0)')


if __name__ == '__main__':
    main()
