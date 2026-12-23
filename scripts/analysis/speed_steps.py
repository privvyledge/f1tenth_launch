#!/usr/bin/env python3
"""Speed and zero-steer numbers from constant-command windows in a bag.

Windows come from either:

* ``--passes passes.csv``, the log written by ``straight_pass.py`` (driven
  passes; wall-clock start/end, matched against the bag's receive times), or
* the motor speed command itself (``--auto``): every stretch where
  ``vehicle/commands/motor/speed`` holds one non-zero value. Use this for the
  wheels-up ERPM steps, where the command is published by hand.

Per window it reports:

* ``erpm_meas``  the VESC's own speed estimate (``sensors/core`` state.speed)
* ``erpm_tach``  ERPM implied by the tachometer, Delta displacement / Delta t x 60 /
  counts-per-electrical-rev. The tachometer counts hall transitions, so it is
  right at any speed; ``meas/tach`` below 1 is the low-speed under-read.
* ``v_*``        ground speed from each odometry source present (path length / time)
* ``cnt/m``      tachometer counts per metre against VSLAM, and the
  ``speed_to_erpm_gain`` that implies (= cnt/m x 60 / counts-per-rev). The
  metres are VSLAM's net displacement over the window, not its summed path:
  per-sample jitter lengthens a summed path, most at low speed, where it
  biased the gain several percent low. On a straight pass the two agree.
* ``yaw``        mean yaw rate from the VESC gyro (sign-corrected for its
  upside-down mount, stationary bias removed) and from VSLAM
* ``s0``         the servo value at which this car would have driven straight:
  servo_cmd - gain x atan(L x yaw_rate / v)

With ``--tape tape.csv`` (columns ``label,pass,metres``), each pass's net
tachometer counts are also divided by the tape distance.

Usage:
    python3 speed_steps.py BAG --passes passes.csv [--tape tape.csv]
    python3 speed_steps.py BAG --auto            # wheels-up steps
"""

import argparse
import csv
import math
import os
import statistics
import sys

import numpy as np

CFG_GAIN_STEER = -1.1448   # steering_angle_to_servo_gain
CFG_GAIN_SPEED = 3940.0    # speed_to_erpm_gain (3750 before 2026-12-18)


# ------------------------------------------------------------- pure logic ----
def windows_from_cmd(t, cmd, min_len=3.0, tol=1.0):
    """Stretches where cmd holds one non-zero value for at least min_len s."""
    out, i, n = [], 0, len(t)
    while i < n:
        if abs(cmd[i]) < tol:
            i += 1
            continue
        j = i
        while j + 1 < n and abs(cmd[j + 1] - cmd[i]) < tol:
            j += 1
        if t[j] - t[i] >= min_len:
            out.append((t[i], t[j]))
        i = j + 1
    return out


def sel(t, v, a, b):
    m = (t >= a) & (t <= b)
    return t[m], v[m] if v.ndim == 1 else v[m, :]


def path_speed(t, xy, a, b):
    tt, p = sel(t, xy, a, b)
    if len(tt) < 3 or tt[-1] - tt[0] < 0.5:
        return None
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T)) / (tt[-1] - tt[0]))


def counts_and_metres(t_core, disp, t_odo, xy, a, b):
    """Net tachometer counts and net odometry distance between the same two instants:
    the first and last odometry samples in [a, b] that the tachometer also covers."""
    tt, p = sel(t_odo, xy, max(a, t_core[0]), min(b, t_core[-1]))
    if len(tt) < 2 or tt[-1] - tt[0] < 0.5:
        return None, None
    c0, c1 = np.interp([tt[0], tt[-1]], t_core, disp)
    return float(c1 - c0), float(np.hypot(*(p[-1] - p[0])))


def read_tape(path):
    """label,pass,metres rows -> {(label, pass): metres}; a header row is optional.

    0 metres means the car did not move on that pass.
    """
    out = {}
    with open(path) as fh:
        for row in csv.reader(fh):
            row = [c.strip() for c in row]
            if len(row) < 3 or not row[0] or row[0].startswith('#') or row[0] == 'label':
                continue
            metres = float(row[2])
            if not (math.isfinite(metres) and metres >= 0):
                sys.exit(f'{path}: tape reading {row[2]!r} for {row[0]},{row[1]} is not a distance')
            out[(row[0], row[1])] = metres
    return out


def heading_rate(t, yaw, a, b):
    tt, y = sel(t, yaw, a, b)
    if len(tt) < 3 or tt[-1] - tt[0] < 0.5:
        return None
    y = np.unwrap(y)
    return float(np.polyfit(tt - tt[0], y, 1)[0])


def tach_erpm(t, disp, a, b, cpr):
    tt, d = sel(t, disp, a, b)
    if len(tt) < 2 or tt[-1] == tt[0]:
        return None
    return float((d[-1] - d[0]) / (tt[-1] - tt[0]) * 60.0 / cpr)


def stationary_mask(t_core, erpm, t_imu, windows, min_len=3.0, erpm_tol=50.0):
    """IMU samples taken while the wheels were still and no window was active."""
    still = np.abs(erpm) < erpm_tol
    keep = np.zeros(len(t_imu), bool)
    i, n = 0, len(t_core)
    while i < n:
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and still[j + 1]:
            j += 1
        if t_core[j] - t_core[i] >= min_len:
            keep |= (t_imu >= t_core[i] + 0.5) & (t_imu <= t_core[j] - 0.5)
        i = j + 1
    for a, b in windows:
        keep &= ~((t_imu >= a - 1.0) & (t_imu <= b + 3.0))
    return keep


# --------------------------------------------------------------- bag read ----
def read_bag(bag, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {m.name: m.type for m in r.get_all_topics_and_types()}
    p = f'/{ns.strip("/")}'
    want = {
        'core': f'{p}/vehicle/sensors/core',
        'cmd_erpm': f'{p}/vehicle/commands/motor/speed',
        'cmd_servo': f'{p}/vehicle/commands/servo/position',
        'imu': f'{p}/vehicle/sensors/imu/raw',
        'vslam': f'{p}/visual_slam/tracking/odometry',
        'rf2o': f'{p}/odom/rf2o',
        'ekf': f'{p}/odometry/local',
    }
    present = {k: v for k, v in want.items() if v in types}
    if 'core' not in present:
        sys.exit(f'{want["core"]} is not in the bag')
    r.set_filter(rosbag2_py.StorageFilter(topics=list(present.values())))
    by_topic = {v: k for k, v in present.items()}
    cls = {k: get_message(types[v]) for k, v in present.items()}
    raw = {k: [] for k in present}
    while r.has_next():
        topic, data, t = r.read_next()
        k = by_topic[topic]
        m = deserialize_message(data, cls[k])
        t *= 1e-9
        if k == 'core':
            raw[k].append((t, m.state.speed, m.state.displacement))
        elif k in ('cmd_erpm', 'cmd_servo'):
            raw[k].append((t, m.data))
        elif k == 'imu':
            raw[k].append((t, m.angular_velocity.z))
        else:
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            raw[k].append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw))
    return {k: np.array(v, float) for k, v in raw.items() if v}


# ----------------------------------------------------------------- report ----
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--passes', help='straight_pass.py log CSV')
    src.add_argument('--auto', action='store_true',
                     help='windows from the motor speed command (wheels-up steps)')
    ap.add_argument('--tape', help='CSV label,pass,metres for taped passes')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--settle', type=float, default=1.0,
                    help='seconds dropped from the start of each window')
    ap.add_argument('--cpr', type=float, default=6.0,
                    help='tachometer counts per electrical revolution (VESC FOC: 6)')
    ap.add_argument('--wheelbase', type=float, default=0.256)
    ap.add_argument('--imu-sign', type=float, default=-1.0,
                    help='base-frame yaw rate = sign x imu/raw z (the VESC IMU is mounted '
                         'upside down, so -1)')
    args = ap.parse_args()

    d = read_bag(args.bag, args.ns)
    core = d['core']
    t_c, erpm, disp = core[:, 0], core[:, 1], core[:, 2]

    if args.auto:
        if 'cmd_erpm' not in d:
            sys.exit('no motor speed command in the bag; use --passes')
        wins = [(a, b, None) for a, b in windows_from_cmd(d['cmd_erpm'][:, 0], d['cmd_erpm'][:, 1])]
    else:
        with open(args.passes) as fh:
            wins = [(float(r['t_start']), float(r['t_end']), r) for r in csv.DictReader(fh)
                    if r['completed'] == '1']
        wins = [w for w in wins if w[0] >= t_c[0] and w[1] <= t_c[-1]]
        if not wins:
            sys.exit('no completed pass from the log falls inside this bag')
    tape = read_tape(args.tape) if args.tape else {}
    if tape:
        keys = [(m['label'], m['pass']) for _, _, m in wins if m]
        dup = sorted({k for k in keys if keys.count(k) > 1})
        if dup:
            # a restarted straight_pass.py numbers its passes from 1 again
            print(f'WARNING: completed passes repeat a label/pass pair {dup}; a tape reading '
                  'cannot tell them apart. Use a new --label after a restart.')

    bias = 0.0
    if 'imu' in d:
        imu = d['imu']
        keep = stationary_mask(t_c, erpm, imu[:, 0], [(a, b) for a, b, _ in wins])
        if keep.sum() > 200:
            bias = float(np.mean(args.imu_sign * imu[keep, 1]))
            print(f'gyro bias from {keep.sum()} stationary samples: {bias:+.5f} rad/s '
                  f'(base frame)')
        else:
            print('WARNING: under 200 stationary gyro samples -- park the car for 30 s in '
                  'the bag before the passes; yaw rates below are NOT bias-corrected')

    odo = [k for k in ('vslam', 'rf2o', 'ekf') if k in d]
    hdr = (f'{"window":>14} {"cmd":>7} {"erpm_meas":>9} {"erpm_tach":>9} {"meas/tach":>9} '
           + ''.join(f'{"v_" + k:>8}' for k in odo)
           + f' {"cnt/m":>7} {"gain":>6} {"yaw_imu":>8} {"yaw_vsl":>8} {"servo":>7} {"s0":>7}')
    print('\n' + hdr)
    print('-' * len(hdr))
    rows = []
    t_first = t_c[0]
    for a0, b, meta in wins:
        a = a0 + args.settle
        if b - a < 1.0:
            continue
        r = {'label': meta['label'] if meta else 'auto', 'pass': meta['pass'] if meta else ''}
        cmd = float(np.mean(sel(d['cmd_erpm'][:, 0], d['cmd_erpm'][:, 1], a, b)[1])) \
            if 'cmd_erpm' in d else float('nan')
        r['erpm_meas'] = float(np.mean(sel(t_c, erpm, a, b)[1]))
        r['erpm_tach'] = tach_erpm(t_c, disp, a, b, args.cpr)
        for k in odo:
            r['v_' + k] = path_speed(d[k][:, 0], d[k][:, 1:3], a, b)
        v_ref = r.get('v_vslam') or r.get('v_rf2o') or (r['erpm_tach'] or 0) / CFG_GAIN_SPEED
        dcnt, dl = (counts_and_metres(t_c, disp, d['vslam'][:, 0], d['vslam'][:, 1:3], a, b)
                    if 'vslam' in d else (None, None))
        r['cnt_m'] = dcnt / dl if dl else None
        r['gain'] = r['cnt_m'] * 60.0 / args.cpr if r['cnt_m'] else None
        r['yaw_imu'] = (float(np.mean(args.imu_sign * sel(d['imu'][:, 0], d['imu'][:, 1], a, b)[1]))
                        - bias) if 'imu' in d else None
        r['yaw_vsl'] = heading_rate(d['vslam'][:, 0], d['vslam'][:, 3], a, b) if 'vslam' in d else None
        r['servo'] = float(np.mean(sel(d['cmd_servo'][:, 0], d['cmd_servo'][:, 1], a, b)[1])) \
            if 'cmd_servo' in d else None
        yaw = r['yaw_imu'] if r['yaw_imu'] is not None else r['yaw_vsl']
        r['s0'] = (r['servo'] - CFG_GAIN_STEER * math.atan(args.wheelbase * yaw / v_ref)
                   if r['servo'] is not None and yaw is not None and v_ref and v_ref > 0.1
                   else None)
        if meta and (meta['label'], meta['pass']) in tape:
            # whole pass, including the ramps, against the tape
            lo, hi = a0 - 0.5, b + 3.0
            seg = sel(t_c, disp, lo, hi)[1]
            metres = tape[(meta['label'], meta['pass'])]
            if metres > 0:
                r['tape_cnt_m'] = float(seg[-1] - seg[0]) / metres
            else:
                # the car never moved: no distance to calibrate on, and any
                # odometry "distance" in the window is noise
                r['gain'] = r['cnt_m'] = r['s0'] = None
                r['no_move'] = (cmd, float(seg[-1] - seg[0]))
        rows.append(r)

        def f(x, w, p):
            return f'{x:>{w}.{p}f}' if x is not None else f'{"-":>{w}}'
        print(f'{a - t_first:6.1f}-{b - t_first:6.1f} {cmd:7.0f} {r["erpm_meas"]:9.0f} '
              f'{f(r["erpm_tach"], 9, 0)} '
              f'{f(r["erpm_meas"] / r["erpm_tach"] if r["erpm_tach"] else None, 9, 3)} '
              + ''.join(f(r['v_' + k], 8, 3) for k in odo)
              + f' {f(r["cnt_m"], 7, 1)} {f(r["gain"], 6, 0)} {f(r["yaw_imu"], 8, 4)} '
              f'{f(r["yaw_vsl"], 8, 4)} {f(r["servo"], 7, 4)} {f(r["s0"], 7, 4)}')

    print('\n--- summary ---')
    s0s = [r['s0'] for r in rows if r['s0'] is not None]
    if s0s:
        sd = statistics.stdev(s0s) if len(s0s) > 1 else float('nan')
        print(f'zero-steer servo s0: mean {statistics.fmean(s0s):.4f}, sd {sd:.4f}, '
              f'n={len(s0s)}  (configured 0.550 since 2026-12-19, 0.545 from 2026-12-18, 0.56 before)')
    gains = [r['gain'] for r in rows if r['gain']]
    if gains:
        print(f'speed_to_erpm_gain vs VSLAM: median {statistics.median(gains):.0f} '
              f'(range {min(gains):.0f}-{max(gains):.0f}, n={len(gains)}; configured {CFG_GAIN_SPEED:.0f})')
    tg = [r['tape_cnt_m'] * 60.0 / args.cpr for r in rows if r.get('tape_cnt_m')]
    if tg:
        print(f'speed_to_erpm_gain vs tape:  median {statistics.median(tg):.0f} '
              f'(range {min(tg):.0f}-{max(tg):.0f}, n={len(tg)})')
    still = [r for r in rows if 'no_move' in r]
    if still:
        print('passes taped at 0 m (did not move; left out of s0 and both gains):')
        for r in still:
            c, n = r['no_move']
            print(f'  {r["label"]} {r["pass"]}: commanded {c:.0f} ERPM, tachometer {n:+.0f} counts'
                  + ('   <-- the wheels turned: wheelspin, or a wrong tape row' if abs(n) > 12 else ''))
    rat = [(r['erpm_tach'], r['erpm_meas'] / r['erpm_tach']) for r in rows if r['erpm_tach']]
    if rat:
        print('VESC speed estimate vs tachometer (meas/tach) by speed:')
        for e, q in sorted(rat):
            print(f'  {e:7.0f} ERPM  {q:.3f}' + ('   <-- under-reads' if q < 0.95 else ''))


if __name__ == '__main__':
    main()
