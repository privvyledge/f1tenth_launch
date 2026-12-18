#!/usr/bin/env python3
"""Steering backlash and small-step lag about a base curvature, from a driven bag.

Analyses the runs of ``command_steps.py square`` (both ``--shape square`` and
``--shape steps``): one bag plus the segment log(s) that script wrote.

Realized curvature is yaw rate over rear-axle speed:

* yaw rate: ``vehicle/sensors/imu/raw`` gyro-z, negated (``imu_link`` is mounted
  roll 180 deg, so raw z is opposite to base_link yaw), minus a bias taken as
  the median over every sample where the tachometer says the car is still;
* speed: the VESC tachometer (``state.displacement``) over --counts-per-m. Not
  ``state.speed``: that ERPM estimate reads low below ~900 ERPM.

Curvatures are reported with the turn's sign removed, so left and right runs
read the same way (base 0.85 means 0.85 1/m into the turn on either side).

Reports
  1. Operating point: realized base curvature over commanded, per side, from
     the last --runin-window s of each run-in.
  2. Square wave: per amplitude a, the realized up - down difference over the
     last --square-window s of the two halves of each period, against the
     commanded 2a.
     Fitted to  diff = g * max(0, 2a - w): w is the total play (backlash width)
     in curvature, w/2 the half-width. Error bars by bootstrap over the pairs.
  3. Steps: hysteresis at the base level, realized base after coming down from
     base + a minus after coming up from base - a. With enough amplitude to take
     up the play this equals w directly, at each amplitude.
  4. Every transition, both shapes: dead time d and first-order time constant
     tau, fitted per transition and on the group's normalized mean response.
     Groups: shape, side, amplitude, and whether the step reverses the previous
     step's direction (a reversal has to cross the play first). Time zero is
     the header stamp of the first ``drive`` message carrying the new command,
     so d is command published -> yaw rate measured, including the IMU path.
     The VESC servo PWM runs at 50 Hz, so expect a 0-20 ms spread in d.
  5. Limiter check: transitions where ``vehicle/commands/servo/position`` took
     an intermediate value between the old and new command (the rate limiter in
     ackermann_to_vesc acted). Expected: none at these step sizes.

Precision. On a 2026-05 loop bag the VESC gyro-z read 0.032 rad/s sd at
100 Hz while driving (0.0014 parked). Simulated at that noise with the default
schedule (test_square_steps.py, 20 seeds, true play 0.041 1/m), the steps
hysteresis gives the play to 0.0035 1/m sd and the square-wave fit to 0.008;
both are unbiased and their 68 % intervals cover the truth 68 % / 65 % of the
time. The ensemble lag at a = 0.1 gives t63 = d + tau to 17 ms sd, unbiased,
but d and tau separately only to about 30 ms: they trade off, so quote t63.
The per-transition quartiles
of d and tau are NOT usable at that noise (spreads of 50-100 ms; tau collapses
to the grid floor), and nothing here resolves the 0-20 ms PWM spread. A step
inside the play is reported as "no measurable response".

Usage:
    square_steps.py BAG --log square.csv [--log lagsteps.csv] [--out DIR]
"""

import argparse
import csv
import json
import math
import os
import re
import sys

import numpy as np

WHEELBASE = 0.256      # m
COUNTS_PER_M = 395.2   # tachometer counts per metre: 2026-11-22 tape legs, 1325 counts / 3.353 m
SERVO_GAIN = -1.1448   # vesc.yaml steering_angle_to_servo_gain, only for the unit conversion
NAME_RE = re.compile(r'^(square|steps)([LR])_a([0-9.eE+-]+)$')
TOPICS = {
    'imu': 'vehicle/sensors/imu/raw',
    'core': 'vehicle/sensors/core',
    'drive': 'drive',
    'servo': 'vehicle/commands/servo/position',
    'local': 'odometry/local',
}
D_GRID = np.arange(0.0, 0.4001, 0.0025)
TAU_GRID = np.geomspace(0.005, 0.8, 60)


# ----------------------------------------------------------------- reading --

def _extract(key, m):
    if key == 'imu':
        return (m.angular_velocity.z,)
    if key == 'core':
        return (float(m.state.displacement), float(m.state.speed))
    if key == 'drive':
        return (m.drive.steering_angle, m.drive.speed)
    if key == 'servo':
        return (m.data,)
    return (m.twist.twist.angular.z,)


def _stamp(m, t_recv_ns):
    """Header stamp where there is one (sensor or publish time), else receive time."""
    h = getattr(m, 'header', None)
    if h is not None:
        ns = int(h.stamp.sec) * 1_000_000_000 + int(h.stamp.nanosec)
        if ns > 0:
            return ns * 1e-9
    return t_recv_ns * 1e-9


def _read_rosbag2(bag, want):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    files = os.listdir(bag) if os.path.isdir(bag) else [bag]
    storage = 'mcap' if any(f.endswith('.mcap') for f in files) else 'sqlite3'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {m.name: m.type for m in r.get_all_topics_and_types()}
    present = [t for t in want if t in types]
    cls = {t: get_message(types[t]) for t in present}   # ImportError without vesc_msgs
    r.set_filter(rosbag2_py.StorageFilter(topics=present))
    rows = {k: [] for k in TOPICS}
    while r.has_next():
        topic, data, t = r.read_next()
        m = deserialize_message(data, cls[topic])
        k = want[topic]
        rows[k].append((_stamp(m, t),) + _extract(k, m))
    return rows


def _read_rosbags(bag, want):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    rows = {k: [] for k in TOPICS}
    with AnyReader([Path(bag)]) as r:
        conns = [c for c in r.connections if c.topic in want]
        for c, t, data in r.messages(connections=conns):
            m = r.deserialize(data, c.msgtype)
            k = want[c.topic]
            rows[k].append((_stamp(m, t),) + _extract(k, m))
    return rows


def read_bag(bag, ns):
    """{key: array (n, 1 + k)} sorted by time; keys whose topic is absent are left out.
    rosbag2_py where the message packages are importable (the robot image),
    otherwise rosbags, which takes the definitions from the mcap itself."""
    p = '/' + ns.strip('/')
    want = {f'{p}/{v}': k for k, v in TOPICS.items()}
    try:
        rows = _read_rosbag2(bag, want)
    except ImportError:
        rows = _read_rosbags(bag, want)
    out = {}
    for k, v in rows.items():
        if v:
            a = np.array(v, float)
            out[k] = a[np.argsort(a[:, 0], kind='stable')]
    return out


def read_logs(paths):
    """Segment rows of command_steps.py square runs, sorted by start time."""
    segs = []
    for path in paths:
        with open(path, newline='') as fh:
            for r in csv.DictReader(fh):
                m = NAME_RE.match(r['name'])
                if r['mode'] != 'square' or not m:
                    continue
                segs.append({
                    'shape': m.group(1), 'side': m.group(2), 'a': float(m.group(3)),
                    'name': r['name'], 'cycle': int(r['cycle']), 'seg': int(r['segment']),
                    'speed': float(r['speed']), 'steer': float(r['steer_rad']),
                    't0': float(r['t_start']), 't1': float(r['t_end']),
                    'done': r['completed'] == '1',
                })
    segs.sort(key=lambda s: s['t0'])
    return segs


# ---------------------------------------------------------------- signals --

class Signals:
    """Yaw rate and tachometer speed on the bag's own clock."""

    def __init__(self, data, cpm, still_speed=0.003, bias=None):
        if 'imu' not in data or 'core' not in data:
            sys.exit('the bag needs vehicle/sensors/imu/raw and vehicle/sensors/core')
        self.t_imu = data['imu'][:, 0]
        self.t_core = data['core'][:, 0]
        self.disp = data['core'][:, 1].copy()
        self.cpm = cpm
        gz = -data['imu'][:, 1]
        if bias is None:
            v = self.speed(self.t_imu, 0.5)
            still = np.abs(v) < still_speed
            if still.sum() < 300:
                sys.exit(f'only {still.sum()} still IMU samples for the gyro bias; '
                         'record the still start, or pass --gyro-bias')
            bias = float(np.median(gz[still]))
            self.n_still = int(still.sum())
        else:
            self.n_still = 0
        self.bias = bias
        self.wz = gz - bias

    def flip_tach(self):
        self.disp = -self.disp

    def speed(self, t, half):
        """Mean speed over [t - half, t + half], clipped to the bag."""
        lo = np.maximum(t - half, self.t_core[0])
        hi = np.minimum(t + half, self.t_core[-1])
        dt = np.maximum(hi - lo, 1e-6)
        return (np.interp(hi, self.t_core, self.disp)
                - np.interp(lo, self.t_core, self.disp)) / self.cpm / dt

    def covers(self, a, b):
        return a >= self.t_imu[0] and b <= self.t_imu[-1] and a >= self.t_core[0] and b <= self.t_core[-1]

    def mean_speed(self, a, b):
        """Least-squares slope of the tachometer over [a, b]. Endpoint differences
        carry a +-1 count error, 2 % of a 0.3 s window at 0.4 m/s; the slope uses
        every sample."""
        m = (self.t_core >= a) & (self.t_core <= b)
        if m.sum() < 5:
            return math.nan
        t = self.t_core[m] - self.t_core[m].mean()
        return float((t * (self.disp[m] - self.disp[m].mean())).sum() / (t * t).sum()) / self.cpm

    def window_curvature(self, a, b, start, pad=0.5):
        """(mean yaw rate) / (speed over [a - pad, b], not before the segment's
        start) over [a, b], and the same for the window's two halves at that speed.
        Never past b: the next thing may be a stop."""
        v = self.mean_speed(max(a - pad, start), b)

        def k(lo, hi):
            m = (self.t_imu >= lo) & (self.t_imu <= hi)
            return float(self.wz[m].mean()) / v if m.sum() and v > 0.1 else math.nan
        mid = 0.5 * (a + b)
        return k(a, b), v, k(a, mid), k(mid, b)

    def curvature_series(self, a, b):
        """Yaw rate over [a, b] divided by one speed for the whole interval: the
        dynamics stay in the yaw rate, and tachometer quantization adds no noise."""
        m = (self.t_imu >= a) & (self.t_imu <= b)
        return self.t_imu[m], self.wz[m] / self.mean_speed(a, b)


# ------------------------------------------------------------------ fitting --

def fit_step(t_rel, y):
    """y = k0 + D * (1 - exp(-(t - d) / tau)) for t > d, else k0. Grid in d and tau,
    least squares in k0 and D. Returns dict or None."""
    n = len(y)
    if n < 20:
        return None
    best = None
    sy = y.sum()
    for tau in TAU_GRID:
        x = t_rel[None, :] - D_GRID[:, None]
        h = np.where(x > 0, -np.expm1(-np.clip(x, 0, None) / tau), 0.0)
        sh = h.sum(1)
        shh = (h * h).sum(1)
        shy = h @ y
        det = n * shh - sh * sh
        ok = det > 1e-9
        dd = np.where(ok, (n * shy - sh * sy) / np.where(ok, det, 1), 0.0)
        k0 = (sy - dd * sh) / n
        res = ((y[None, :] - k0[:, None] - dd[:, None] * h) ** 2).sum(1)
        res = np.where(ok, res, np.inf)
        i = int(np.argmin(res))
        if best is None or res[i] < best[0]:
            best = (res[i], D_GRID[i], tau, k0[i], dd[i])
    res, d, tau, k0, dd = best
    return {'d': float(d), 'tau': float(tau), 't63': float(d + tau), 'k0': float(k0),
            'step': float(dd), 'rms': float(math.sqrt(res / n))}


def fit_backlash(two_a, pairs, n_boot=500, seed=0):
    """diff = g * max(0, 2a - w), weighted by 1/sem^2 per amplitude. Bootstrap the
    pairs within each amplitude for the 16-84 % range of w and g."""
    two_a = np.asarray(two_a, float)

    def solve(means, sems):
        wt = 1.0 / np.maximum(sems, 1e-6) ** 2
        best = None
        for w in np.linspace(0.0, two_a.max(), 801):
            x = np.maximum(0.0, two_a - w)
            if not x.any():
                continue
            g = float((wt * means * x).sum() / (wt * x * x).sum())
            cost = float((wt * (means - g * x) ** 2).sum())
            if best is None or cost < best[0]:
                best = (cost, w, g)
        return best[1], best[2]

    def stats(ps):
        means = np.array([np.mean(p) for p in ps])
        sems = np.array([np.std(p, ddof=1) / math.sqrt(len(p)) if len(p) > 1 else 1.0
                         for p in ps])
        return means, sems

    w, g = solve(*stats(pairs))
    rng = np.random.default_rng(seed)
    ws, gs = [], []
    for _ in range(n_boot):
        bp = [np.asarray(p)[rng.integers(0, len(p), len(p))] for p in pairs]
        bw, bg = solve(*stats(bp))
        ws.append(bw)
        gs.append(bg)
    return {'w': float(w), 'g': float(g),
            'w_16_84': [float(np.percentile(ws, 16)), float(np.percentile(ws, 84))],
            'g_16_84': [float(np.percentile(gs, 16)), float(np.percentile(gs, 84))]}


# ----------------------------------------------------------------- analysis --

def runs(segs):
    """Uninterrupted attempts: consecutive segments of one cycle with no gap."""
    out, cur = [], []
    for s in segs:
        if (cur and s['name'] == cur[-1]['name'] and s['cycle'] == cur[-1]['cycle']
                and s['seg'] == cur[-1]['seg'] + 1 and cur[-1]['done']
                and abs(s['t0'] - cur[-1]['t1']) < 0.05):
            cur.append(s)
        else:
            if cur:
                out.append(cur)
            cur = [s]
    if cur:
        out.append(cur)
    return out


def command_time(data, s):
    """Header stamp of the first `drive` message carrying segment s's steering."""
    if 'drive' not in data:
        return s['t0'], False
    d = data['drive']
    m = (d[:, 0] >= s['t0'] - 0.05) & (d[:, 0] <= s['t0'] + 0.2) & (np.abs(d[:, 1] - s['steer']) < 5e-5)
    if not m.any():
        return s['t0'], False
    return float(d[m, 0][0]), True


def servo_check(data, t_cmd, t_end):
    """Intermediate servo values between old and new command, and onset latency."""
    if 'servo' not in data:
        return None
    sv = data['servo']
    before = sv[(sv[:, 0] >= t_cmd - 0.3) & (sv[:, 0] < t_cmd - 0.005), 1]
    after_m = (sv[:, 0] >= t_cmd - 0.005) & (sv[:, 0] <= t_end)
    after = sv[after_m]
    if len(before) == 0 or len(after) < 3:
        return None
    old = float(np.median(before[-5:]))
    new = float(np.median(after[-5:, 1]))
    if abs(new - old) < 1e-6:
        return None
    frac = (after[:, 1] - old) / (new - old)
    inter = int(((frac > 0.1) & (frac < 0.9)).sum())
    crossed = np.nonzero(frac > 0.5)[0]
    onset = float(after[crossed[0], 0] - t_cmd) if len(crossed) else math.nan
    return {'intermediate': inter, 'servo_onset': onset, 'servo_step': new - old}


def analyse(data, segs, ns_args):
    a = ns_args
    sig = Signals(data, a.counts_per_m, bias=a.gyro_bias)
    sgn = {'L': 1.0, 'R': -1.0}

    def kc(s):   # commanded curvature, turn sign removed
        return sgn[s['side']] * math.tan(s['steer']) / a.wheelbase

    segs = [s for s in segs if sig.covers(s['t0'] - 0.5, s['t1'])]
    if not segs:
        sys.exit('no logged segment falls inside the bag')
    net = sum(float(sig.speed(np.array([0.5 * (s['t0'] + s['t1'])]), 0.5 * (s['t1'] - s['t0']))[0])
              for s in segs)
    flipped = net < 0
    if flipped:
        sig.flip_tach()
    report = {'n_segments': len(segs), 'gyro_bias': sig.bias, 'n_still': sig.n_still,
              'tach_flipped': flipped}

    # Sign check against the EKF (REP-103), independent of the imu_link mounting.
    if 'local' in data:
        lo = data['local']
        wl = np.interp(sig.t_imu, lo[:, 0], lo[:, 1])
        mv = (np.abs(wl) > 0.1) & (sig.t_imu >= lo[0, 0]) & (sig.t_imu <= lo[-1, 0])
        if mv.sum() > 100:
            report['yaw_sign_check'] = {
                'corr_vs_odometry_local': float(np.corrcoef(sig.wz[mv], wl[mv])[0, 1]),
                'sd_ratio_local_to_gyro': float(wl[mv].std() / sig.wz[mv].std()),
                'n': int(mv.sum())}

    # Base curvature per run, from segment 0.
    seg_rows = []
    attempts = runs(segs)
    for run in attempts:
        base = kc(run[0]) if run[0]['seg'] == 0 else None
        for s in run:
            if not s['done']:
                continue
            win = a.runin_window if s['seg'] == 0 else (
                a.square_window if s['shape'] == 'square' else a.steps_window)
            if s['t1'] - s['t0'] < win + 0.05:
                continue
            k, v, k1, k2 = (sgn[s['side']] * x if i != 1 else x
                            for i, x in enumerate(sig.window_curvature(s['t1'] - win, s['t1'], s['t0'])))
            c = kc(s)
            if base is None:
                level = '?'
            elif s['seg'] == 0:
                level = 'runin'
            else:
                level = 'hi' if c > base + 0.5 * s['a'] else 'lo' if c < base - 0.5 * s['a'] else 'base'
            seg_rows.append(dict(s, k_cmd=c, k_real=k, v=v, k_first_half=k1, k_second_half=k2,
                                 level=level, run=id(run)))

    # 1. operating point
    op = {}
    for side in 'LR':
        r = [x for x in seg_rows if x['side'] == side and x['level'] == 'runin' and np.isfinite(x['k_real'])]
        if r:
            ratio = np.array([x['k_real'] / x['k_cmd'] for x in r])
            op[side] = {'k_cmd': r[0]['k_cmd'], 'k_real_mean': float(np.mean([x['k_real'] for x in r])),
                        'gain_mean': float(ratio.mean()),
                        'gain_sd': float(ratio.std(ddof=1)) if len(r) > 1 else math.nan, 'n': len(r)}
    report['operating_point'] = op

    # 2. square wave
    sq = {}
    for side in 'LR':
        per_a = {}
        for run in attempts:
            if run[0]['shape'] != 'square' or run[0]['side'] != side:
                continue
            rs = [x for x in seg_rows if x['run'] == id(run) and x['level'] in ('hi', 'lo')]
            by_seg = {x['seg']: x for x in rs}
            for x in rs:
                # One pair per period (segments 1-2, 3-4, ...): overlapping pairs share a
                # half period, are correlated, and would make the bootstrap too narrow.
                y = by_seg.get(x['seg'] + 1)
                if x['seg'] % 2 != 1 or y is None or not (np.isfinite(x['k_real']) and np.isfinite(y['k_real'])):
                    continue
                hi, lo = (x, y) if x['level'] == 'hi' else (y, x)
                if hi['level'] == lo['level']:
                    continue
                d = per_a.setdefault(x['a'], {'diff': [], 'settle': []})
                d['diff'].append(hi['k_real'] - lo['k_real'])
                d['settle'].append((hi['k_second_half'] - hi['k_first_half'])
                                   - (lo['k_second_half'] - lo['k_first_half']))
        if not per_a:
            continue
        amps = sorted(per_a)
        rows = {}
        for amp in amps:
            dv = np.array(per_a[amp]['diff'])
            rows[amp] = {'n': len(dv), 'diff_mean': float(dv.mean()),
                         'diff_sem': float(dv.std(ddof=1) / math.sqrt(len(dv))) if len(dv) > 1 else math.nan,
                         'ratio_to_2a': float(dv.mean() / (2 * amp)),
                         'still_settling': float(np.mean(per_a[amp]['settle']))}
        fit = fit_backlash([2 * x for x in amps], [per_a[x]['diff'] for x in amps]) if len(amps) >= 2 else None
        sq[side] = {'per_amplitude': rows, 'backlash_fit': fit}
    report['square'] = sq

    # 3. steps hysteresis at the base level
    hy = {}
    for run in attempts:
        if run[0]['shape'] != 'steps':
            continue
        rs = [x for x in seg_rows if x['run'] == id(run) and x['seg'] >= 1]
        by_seg = {x['seg']: x for x in rs}
        from_hi, from_lo = [], []
        for x in rs:
            p = by_seg.get(x['seg'] - 1)
            if x['level'] != 'base' or p is None or not np.isfinite(x['k_real']):
                continue
            (from_hi if p['level'] == 'hi' else from_lo).append(x)
        diffs = []
        for h in from_hi:
            nxt = [lo for lo in from_lo if lo['seg'] > h['seg']]
            if nxt:
                diffs.append(h['k_real'] - nxt[0]['k_real'])
        key = (run[0]['side'], run[0]['a'])
        hy.setdefault(key, []).extend(diffs)
    report['steps_hysteresis'] = {
        f'{s}_a{amp:g}': {'n': len(v), 'w_mean': float(np.mean(v)),
                          'w_sem': float(np.std(v, ddof=1) / math.sqrt(len(v))) if len(v) > 1 else math.nan}
        for (s, amp), v in sorted(hy.items()) if v}

    # 4/5. transitions
    trans = []
    for run in attempts:
        prev_dir = None
        for p, s in zip(run, run[1:]):
            if not (p['done'] and s['done']):
                break
            dk = kc(s) - kc(p)
            direction = 1 if dk > 0 else -1
            reversal = None if prev_dir is None else direction != prev_dir
            prev_dir = direction
            if reversal is None:      # the first step: what came before the run-in is unknown
                continue
            t_cmd, found = command_time(data, s)
            pre = min(0.25, p['t1'] - p['t0'] - 0.05)
            post = s['t1'] - t_cmd - 0.02
            if pre < 0.1 or post < 0.3 or not sig.covers(t_cmd - pre, t_cmd + post):
                continue
            t, k = sig.curvature_series(t_cmd - pre, t_cmd + post)
            k = sgn[s['side']] * k
            f = fit_step(t - t_cmd, k)
            if f is None:
                continue
            sc = servo_check(data, t_cmd, s['t1'])
            trans.append(dict(shape=s['shape'], side=s['side'], a=s['a'], seg=s['seg'],
                              t_cmd=t_cmd, drive_found=found, k_from=kc(p), k_to=kc(s), dk_cmd=dk,
                              direction=direction, reversal=reversal,
                              gain=f['step'] / dk, **f,
                              **(sc or {'intermediate': -1, 'servo_onset': math.nan, 'servo_step': math.nan}),
                              _t=t - t_cmd, _k=k))
    groups = {}
    for x in trans:
        groups.setdefault((x['shape'], x['side'], x['a'], x['reversal']), []).append(x)
    lag = {}
    for (shape, side, amp, rev), xs in sorted(groups.items()):
        lo_t = -min(0.25, min(-x['_t'][0] for x in xs))
        hi_t = min(x['_t'][-1] for x in xs)
        grid = np.arange(lo_t, hi_t, 0.01)
        ys = []
        for x in xs:
            pre = x['_t'] < 0
            k0 = x['_k'][pre].mean() if pre.any() else x['k0']
            ys.append((np.interp(grid, x['_t'], x['_k']) - k0) / x['dk_cmd'])
        ens = fit_step(grid, np.mean(ys, axis=0))
        q = lambda key: [float(np.percentile([x[key] for x in xs], p)) for p in (25, 50, 75)]
        lag[f'{shape}_{side}_a{amp:g}_{"rev" if rev else "same"}'] = {
            'n': len(xs), 'ensemble': ens,
            'd_q25_50_75': q('d'), 'tau_q25_50_75': q('tau'), 't63_q25_50_75': q('t63'),
            'gain_q25_50_75': q('gain')}
    report['lag'] = lag
    checked = [x for x in trans if x['intermediate'] >= 0]
    report['limiter'] = {
        'transitions': len(trans), 'servo_checked': len(checked),
        'with_intermediate_servo': sum(1 for x in checked if x['intermediate'] > 0),
        'drive_stamp_found': sum(1 for x in trans if x['drive_found']),
        'servo_onset_median_s': float(np.nanmedian([x['servo_onset'] for x in checked])) if checked else math.nan}
    return report, seg_rows, trans


# ------------------------------------------------------------------ output --

def print_report(rep, wheelbase, k_base):
    dk_to_rad = wheelbase / (1 + (wheelbase * k_base) ** 2)   # d(delta)/d(kappa) at the base
    print(f"segments {rep['n_segments']}, gyro bias {rep['gyro_bias']:+.5f} rad/s "
          f"({rep['n_still']} still samples), tach flipped: {rep['tach_flipped']}")
    if 'yaw_sign_check' in rep:
        c = rep['yaw_sign_check']
        flag = '' if c['corr_vs_odometry_local'] > 0.8 else (
            '   <-- weak: either the yaw sign is wrong or odometry/local is unhealthy '
            '(its yaw-rate sd should be ~1x the gyro\'s); section 1 settles the sign')
        print(f"yaw sign vs odometry/local: corr {c['corr_vs_odometry_local']:+.3f}, "
              f"sd ratio {c['sd_ratio_local_to_gyro']:.2f} (n {c['n']}){flag}")
    print('\n1. operating point (realized / commanded base curvature)')
    for side, o in rep['operating_point'].items():
        print(f"   {side}: commanded {o['k_cmd']:.3f}, realized {o['k_real_mean']:.3f} 1/m, "
              f"gain {o['gain_mean']:.3f} sd {o['gain_sd']:.3f} (n {o['n']})"
              + ('   <-- NEGATIVE: the yaw sign is wrong; nothing below is valid'
                 if o['gain_mean'] < 0 else ''))
    print('\n2. square wave: realized up - down vs commanded 2a')
    for side, s in rep['square'].items():
        for amp, r in s['per_amplitude'].items():
            print(f"   {side} a {amp:g}: diff {r['diff_mean']:.4f} +- {r['diff_sem']:.4f} 1/m "
                  f"= {r['ratio_to_2a']:.2f} x 2a (n {r['n']}), still settling {r['still_settling']:+.4f}")
        f = s['backlash_fit']
        if f:
            w = f['w']
            print(f"   {side} backlash fit: w {w:.4f} 1/m [{f['w_16_84'][0]:.4f}, {f['w_16_84'][1]:.4f}], "
                  f"g {f['g']:.3f}; half-width {w / 2:.4f} 1/m = {math.degrees(w / 2 * dk_to_rad):.2f} deg "
                  f"= {abs(SERVO_GAIN) * w / 2 * dk_to_rad:.4f} servo")
    if rep['steps_hysteresis']:
        print('\n3. steps: base after coming down minus base after coming up (= w)')
        for key, h in rep['steps_hysteresis'].items():
            print(f"   {key}: {h['w_mean']:.4f} +- {h['w_sem']:.4f} 1/m (n {h['n']}) "
                  f"= {math.degrees(h['w_mean'] * dk_to_rad):.2f} deg total play")
    print('\n4. lag, command published -> yaw rate (ensemble fit; per-transition quartiles)')
    for key, g in rep['lag'].items():
        e = g['ensemble'] or {}
        d, tau, t63, gain = g['d_q25_50_75'], g['tau_q25_50_75'], g['t63_q25_50_75'], g['gain_q25_50_75']
        if not e or abs(e['step']) < 0.2:
            print(f"   {key:22s} n {g['n']:3d}  no measurable response (gain {e.get('step', math.nan):.2f}): "
                  "the step is inside the play, or lost in noise")
            continue
        print(f"   {key:22s} n {g['n']:3d}  ens d {1e3 * e.get('d', math.nan):5.0f} ms "
              f"tau {1e3 * e.get('tau', math.nan):5.0f} ms gain {e.get('step', math.nan):.2f} | "
              f"d {1e3 * d[0]:.0f}/{1e3 * d[1]:.0f}/{1e3 * d[2]:.0f}  tau {1e3 * tau[1]:.0f}  "
              f"t63 {1e3 * t63[0]:.0f}/{1e3 * t63[1]:.0f}/{1e3 * t63[2]:.0f} ms  gain {gain[1]:.2f}")
    lim = rep['limiter']
    print(f"\n5. limiter: {lim['with_intermediate_servo']} of {lim['servo_checked']} transitions had an "
          f"intermediate servo value; drive stamp found for {lim['drive_stamp_found']} of "
          f"{lim['transitions']}; servo onset median {1e3 * lim['servo_onset_median_s']:.1f} ms after drive")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--log', action='append', required=True, help='command_steps.py --log file(s)')
    ap.add_argument('--ns', default='/gosling1')
    ap.add_argument('--counts-per-m', type=float, default=COUNTS_PER_M)
    ap.add_argument('--wheelbase', type=float, default=WHEELBASE)
    ap.add_argument('--gyro-bias', type=float, help='rad/s; default: median over still samples')
    ap.add_argument('--runin-window', type=float, default=1.0, help='s at the end of each run-in')
    ap.add_argument('--square-window', type=float, default=0.3, help='s at the end of each half period')
    ap.add_argument('--steps-window', type=float, default=0.8, help='s at the end of each step level')
    ap.add_argument('--out', help='directory for summary.json, segments.csv, transitions.csv')
    args = ap.parse_args()

    data = read_bag(args.bag, args.ns)
    segs = read_logs(args.log)
    rep, seg_rows, trans = analyse(data, segs, args)
    k_base = np.median([x['k_cmd'] for x in seg_rows if x['level'] == 'runin'] or [0.85])
    print_report(rep, args.wheelbase, k_base)
    if args.out:
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, 'summary.json'), 'w') as fh:
            json.dump(rep, fh, indent=1, default=str)
        for name, rows in (('segments.csv', seg_rows), ('transitions.csv', trans)):
            rows = [{k: v for k, v in r.items() if not k.startswith('_') and k != 'run'} for r in rows]
            if rows:
                with open(os.path.join(args.out, name), 'w', newline='') as fh:
                    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)
        print(f'\nwrote {args.out}')


if __name__ == '__main__':
    main()
