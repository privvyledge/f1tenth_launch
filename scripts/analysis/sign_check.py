#!/usr/bin/env python3
"""Check every steering, yaw-rate and speed sign on one short driven bag.

The protocol (RUNBOOK_20261205.md, B2-0): park 10 s, then by joystick a LEFT
arc, a RIGHT arc, FORWARD straight and BACKWARD straight, parked about 5 s
between legs. A wrong sign anywhere in the chain fits happily later and gives a
confident, wrong bias or gain, so this runs before any of those fits.

Legs are found from the VESC's own ERPM (|state.speed| above --erpm-moving),
with gaps shorter than --min-gap merged, so nobody has to time anything. The
legs' meaning comes from the protocol order (--order), not from any signal
being checked; --order auto instead labels each moving stretch from the
commanded steering and speed, which is handy on an arbitrary bag but takes the
command chain as the reference, so those two rows are then not judged.

Per leg, each signal's mean over the leg (trimmed by --trim at both ends) is
compared with the sign the leg requires:

    left arc     steering_angle > 0, servo below centre, every yaw rate > 0
    right arc    all of the above < 0
    forward      every odometry vx > 0, tachometer increasing, state.speed > 0
    backward     all of the above < 0  (also the tach-vs-state.speed check)

Yaw rates: both IMUs' gyros are rotated into base_link with the bag's own
tf_static (from each message's header.frame_id), after subtracting the mean
gyro over the parked samples. Odometry yaw rate and vx come from each source's
pose (heading slope, and displacement projected on heading), so twist frame
conventions cannot hide a sign.

A value smaller than its --min-* threshold is UNCLEAR rather than a pass. An
odometry whose pose jumps inside a leg (--max-step, --max-turn) is JUMP: its
sign cannot be read there, and it is not fit to calibrate against. Exit status:
0 all judged rows pass, 1 any FAIL, 2 no FAIL but something UNCLEAR, MISSING or
JUMP.

Usage (in the robot container, or anywhere vesc_msgs is importable):
    python3 sign_check.py /mnt/shared_dir/bags/20261206/signs_1206_*
    python3 sign_check.py BAG --order left,right,forward,backward,forward
    python3 sign_check.py BAG --order auto
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

YAW_SOURCES = ('imu_vesc', 'imu_cam')
ODOM_SOURCES = ('vesc_odom', 'rf2o', 'vslam', 'ekf')


def topics(ns):
    p = f'/{ns.strip("/")}' if ns.strip('/') else ''
    return {
        'core': f'{p}/vehicle/sensors/core',
        'servo': f'{p}/vehicle/commands/servo/position',
        'ackermann': f'{p}/vehicle/ackermann_cmd',
        'imu_vesc': f'{p}/vehicle/sensors/imu/raw',
        'imu_cam': f'{p}/camera/imu',
        'vesc_odom': f'{p}/vehicle/vesc_odom',
        'rf2o': f'{p}/odom/rf2o',
        'vslam': f'{p}/visual_slam/tracking/odometry',
        'ekf': f'{p}/odometry/local',
        'tf_static': f'{p}/tf_static',
    }


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_bag(path, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = yaml.safe_load(open(os.path.join(path, 'metadata.yaml')))
    storage = meta['rosbag2_bagfile_information'].get('storage_identifier', 'mcap')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = {k: v for k, v in topics(ns).items() if v in types}
    if 'core' not in want:
        sys.exit(f'{topics(ns)["core"]} is not in the bag (wrong --ns?)')
    r.set_filter(rosbag2_py.StorageFilter(topics=list(want.values())))
    key = {v: k for k, v in want.items()}
    cls = {k: get_message(types[v]) for k, v in want.items()}
    raw = {k: [] for k in want}
    frames, tf = {}, {}
    while r.has_next():
        topic, data, t = r.read_next()
        k = key[topic]
        m = deserialize_message(data, cls[k])
        t *= 1e-9
        if k == 'core':
            raw[k].append((t, m.state.speed, m.state.displacement))
        elif k == 'servo':
            raw[k].append((t, m.data))
        elif k == 'ackermann':
            raw[k].append((t, m.drive.steering_angle, m.drive.speed))
        elif k.startswith('imu'):
            frames.setdefault(k, m.header.frame_id.lstrip('/'))
            w = m.angular_velocity
            raw[k].append((t, w.x, w.y, w.z))
        elif k == 'tf_static':
            for tr in m.transforms:
                tf[tr.child_frame_id.lstrip('/')] = (tr.header.frame_id.lstrip('/'),
                                                    quat_matrix(tr.transform.rotation))
        else:
            p = m.pose.pose
            raw[k].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
    data = {k: np.array(v, float) for k, v in raw.items() if v and k != 'tf_static'}
    return data, frames, tf


def rot_to_root(frame, tf):
    """(root frame, rotation root<-frame) by walking tf_static parents."""
    R, seen = np.eye(3), set()
    while frame in tf and frame not in seen:
        seen.add(frame)
        parent, Rp = tf[frame]
        R = Rp @ R
        frame = parent
    return frame, R


def base_rotation(frame, tf, base):
    """Rotation base<-frame, or None when the two are not connected."""
    r1, R1 = rot_to_root(frame, tf)
    r2, R2 = rot_to_root(base, tf)
    return R2.T @ R1 if r1 == r2 else None


def find_legs(t, moving, min_gap, min_len):
    legs, start, last = [], None, None
    for ti, mv in zip(t, moving):
        if mv:
            if start is None:
                start = ti
            elif ti - last > min_gap:
                legs.append((start, last))
                start = ti
            last = ti
    if start is not None:
        legs.append((start, last))
    return [(a, b) for a, b in legs if b - a >= min_len]


def window_mean(arr, a, b, col=1):
    sel = (arr[:, 0] >= a) & (arr[:, 0] <= b)
    return float(np.mean(arr[sel, col])) if sel.any() else None


def odom_rates(arr, a, b, max_step, max_turn):
    """(yaw rate rad/s, forward speed m/s, pose jumped) from poses inside [a, b].

    A slope fitted across a pose discontinuity (a filter reset, a relocalisation)
    says nothing about sign, so any single step longer than max_step metres or
    turning more than max_turn radians marks the window as jumped.
    """
    sel = (arr[:, 0] >= a) & (arr[:, 0] <= b)
    t, x, y, yaw = arr[sel, 0], arr[sel, 1], arr[sel, 2], np.unwrap(arr[sel, 3])
    if len(t) < 3 or t[-1] - t[0] < 0.3:
        return None, None, False
    jumped = bool(np.any(np.hypot(np.diff(x), np.diff(y)) > max_step)
                  or np.any(np.abs(np.diff(yaw)) > max_turn))
    wz = float(np.polyfit(t - t[0], yaw, 1)[0])
    dx, dy = np.diff(x), np.diff(y)
    hm = (yaw[1:] + yaw[:-1]) / 2
    fwd = np.sum(dx * np.cos(hm) + dy * np.sin(hm))
    return wz, float(fwd / (t[-1] - t[0])), jumped


def auto_label(d, legs, args):
    """Split moving stretches by commanded steering, label from the commands."""
    if 'ackermann' not in d:
        sys.exit('--order auto needs vehicle/ackermann_cmd in the bag')
    ack = d['ackermann']
    out = []
    for a, b in legs:
        sel = (ack[:, 0] >= a) & (ack[:, 0] <= b)
        t, st, sp = ack[sel, 0], ack[sel, 1], ack[sel, 2]
        cls = np.where(st > args.min_steer, 1, np.where(st < -args.min_steer, -1, 0))
        i = 0
        while i < len(t):
            j = i
            while j + 1 < len(t) and cls[j + 1] == cls[i]:
                j += 1
            if t[j] - t[i] >= args.min_len:
                if cls[i]:
                    lab = 'left' if cls[i] > 0 else 'right'
                else:
                    lab = 'forward' if np.mean(sp[i:j + 1]) > 0 else 'backward'
                out.append((lab, t[i], t[j]))
            i = j + 1
    return out


def judge(value, want, thresh):
    if value is None:
        return 'MISSING'
    if abs(value) < thresh:
        return 'UNCLEAR'
    return 'PASS' if (value > 0) == (want > 0) else 'FAIL'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--order', default='left,right,forward,backward',
                    help="the legs as driven, comma-separated, or 'auto'")
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--servo-centre', type=float, default=0.56)
    ap.add_argument('--erpm-moving', type=float, default=300.0,
                    help='|state.speed| above this counts as moving')
    ap.add_argument('--min-gap', type=float, default=2.0,
                    help='a stop shorter than this does not split a leg, s')
    ap.add_argument('--min-len', type=float, default=1.0, help='shortest leg kept, s')
    ap.add_argument('--trim', type=float, default=0.3, help='seconds cut from each leg end')
    ap.add_argument('--min-yaw', type=float, default=0.05, help='rad/s')
    ap.add_argument('--min-vx', type=float, default=0.05, help='m/s')
    ap.add_argument('--min-steer', type=float, default=0.05, help='rad')
    ap.add_argument('--min-servo', type=float, default=0.02, help='servo units from centre')
    ap.add_argument('--min-erpm', type=float, default=100.0)
    ap.add_argument('--min-tach', type=float, default=20.0, help='counts')
    ap.add_argument('--max-step', type=float, default=0.3,
                    help='odometry pose step, m, above which a leg counts as jumped')
    ap.add_argument('--max-turn', type=float, default=0.35,
                    help='odometry heading step, rad, above which a leg counts as jumped')
    args = ap.parse_args()

    d, frames, tf = read_bag(args.bag, args.ns)
    core = d['core']
    t0 = core[0, 0]
    moving = np.abs(core[:, 1]) > args.erpm_moving
    legs = find_legs(core[:, 0], moving, args.min_gap, args.min_len)

    # Gyros into base_link, minus their parked mean.
    parked = ~moving
    for k in YAW_SOURCES:
        if k not in d:
            continue
        R = base_rotation(frames[k], tf, args.base_frame)
        if R is None:
            print(f'{k}: no tf_static path from {frames[k]!r} to {args.base_frame!r}; '
                  'yaw rate not checked')
            del d[k]
            continue
        wz = d[k][:, 1:4] @ R[2]
        still = np.interp(d[k][:, 0], core[:, 0], parked.astype(float)) > 0.5
        bias = float(np.mean(wz[still])) if still.sum() > 50 else 0.0
        print(f'{k}: frame {frames[k]}, base z = '
              f'{R[2, 0]:+.3f}x {R[2, 1]:+.3f}y {R[2, 2]:+.3f}z of the sensor, '
              f'parked bias {bias:+.5f} rad/s from {int(still.sum())} samples')
        d[k] = np.column_stack([d[k][:, 0], wz - bias])

    if args.order == 'auto':
        labelled = auto_label(d, legs, args)
        ref = {'steering_angle', 'cmd_speed'}
    else:
        order = [s.strip() for s in args.order.split(',')]
        bad = [s for s in order if s not in ('left', 'right', 'forward', 'backward')]
        if bad:
            sys.exit(f'unknown leg names {bad}')
        if len(legs) != len(order):
            print(f'found {len(legs)} moving legs, --order names {len(order)}:', file=sys.stderr)
            for a, b in legs:
                print(f'  {a - t0:7.1f} .. {b - t0:7.1f} s  ({b - a:.1f} s)', file=sys.stderr)
            sys.exit('fix --order (or --min-gap / --erpm-moving) to match the legs above')
        labelled = [(lab, a, b) for lab, (a, b) in zip(order, legs)]
        ref = set()

    rows, verdicts = [], []
    for lab, a, b in labelled:
        a, b = a + args.trim, b - args.trim
        arc = lab in ('left', 'right')
        sgn = 1 if lab in ('left', 'forward') else -1
        checks = []
        if 'ackermann' in d:
            checks.append(('steering_angle', window_mean(d['ackermann'], a, b), sgn if arc else 0,
                           args.min_steer, 'rad'))
            checks.append(('cmd_speed', window_mean(d['ackermann'], a, b, 2),
                           0 if arc else sgn, args.min_vx, 'm/s'))
        if 'servo' in d:
            m = window_mean(d['servo'], a, b)
            checks.append(('servo - centre', None if m is None else m - args.servo_centre,
                           -sgn if arc else 0, args.min_servo, ''))
        for k in YAW_SOURCES:
            if k in d:
                checks.append((f'{k} yaw rate', window_mean(d[k], a, b), sgn if arc else 0,
                               args.min_yaw, 'rad/s'))
        for k in ODOM_SOURCES:
            if k in d:
                wz, vx, jumped = odom_rates(d[k], a, b, args.max_step, args.max_turn)
                checks.append((f'{k} yaw rate', wz, sgn if arc else 0, args.min_yaw, 'rad/s',
                               jumped))
                checks.append((f'{k} vx', vx, 0 if arc else sgn, args.min_vx, 'm/s', jumped))
        sel = (core[:, 0] >= a) & (core[:, 0] <= b)
        checks.append(('state.speed', float(np.mean(core[sel, 1])) if sel.any() else None,
                       0 if arc else sgn, args.min_erpm, 'ERPM'))
        dt = float(core[sel, 2][-1] - core[sel, 2][0]) if sel.sum() > 1 else None
        checks.append(('tachometer delta', dt, 0 if arc else sgn, args.min_tach, 'counts'))

        rows.append(f'\n== {lab}  {a - t0:.1f} .. {b - t0:.1f} s ({b - a:.1f} s)')
        for name, val, want, thr, unit, *jumped in checks:
            if want == 0 or name in ref:
                v = 'ref' if name in ref else ''
            elif jumped and jumped[0]:
                v = 'JUMP (pose discontinuity in this leg; sign not judged)'
                verdicts.append('JUMP')
            else:
                v = judge(val, want, thr)
                verdicts.append(v)
            vs = '-' if val is None else f'{val:+.4f}'
            exp = '' if want == 0 else ('> 0' if want > 0 else '< 0')
            rows.append(f'  {name:22s} {vs:>12s} {unit:7s} {exp:4s} {v}')
    print('\n'.join(rows))

    nfail = verdicts.count('FAIL')
    nunc = verdicts.count('UNCLEAR') + verdicts.count('MISSING') + verdicts.count('JUMP')
    print(f'\n{len(verdicts)} judged: {verdicts.count("PASS")} PASS, {nfail} FAIL, '
          f'{nunc} UNCLEAR/MISSING/JUMP')
    if 'JUMP' in verdicts:
        print('A JUMP is not a sign error, but that odometry is not fit to calibrate against.')
    if nfail:
        print('A FAIL stops B2: find the wrong sign before any bias or gain fit.')
    sys.exit(1 if nfail else 2 if nunc else 0)


if __name__ == '__main__':
    main()
