#!/usr/bin/env python3
"""Breakaway, drop-out and start delay from the B2c bag, on the tachometer.

Two kinds of run, either or both in one bag:

* ``--passes``: the log of ``straight_pass.py`` (fixed small commands). Per pass:
  the start delay (first motor command -> first tachometer motion), whether and
  when the car stopped again while still commanded, its steady speed over the
  last --steady s, and its peak speed (0.2 s windows) against that steady speed.
* ``--ramps``: the log of ``speed_ramp.py`` (0 -> peak -> 0, forward and reverse).
  Per ramp, the motor command at which
    - ``start``   the first motion of at least --min-counts counts began,
    - ``cont``    the motion that was still going at the peak began (equal to
                  ``start`` unless the car moved, stopped and started again),
    - ``drop``    that motion ended on the way down (the last count),
  and the tachometer speed over the --after s that follow ``start``, which shows
  whether the car creeps off at the command or jumps to the speed loop's floor.

Motion is read from ``vehicle/sensors/core`` state.displacement, which counts
hall transitions and is right at any speed (``state.speed`` reads low below
~900 ERPM). Counts in the commanded direction that follow each other within
--gap s form one motion; a longer gap is a stop. The command is
``vehicle/commands/motor/speed`` (ERPM, after the gate and ackermann_to_vesc's
limiter), held from one sample to the next. Both use receive times, so they
share a clock.

Precision. Times come from the 100 Hz ``sensors/core`` poll, so each event is
late by 0-10 ms, and ``drop`` by up to one count interval (125 ms at 0.02 m/s).
On a ramp the command moves peak / ramp per second (0.4 m/s over 10 s: 158
ERPM/s at 3940), so the 20-45 ms command -> wheel delay puts ``start`` 3-7 ERPM
above the true breakaway command and ``drop`` 3-7 ERPM below it.

Report in ERPM (it survives a gain change); the m/s column is ERPM / --erpm-gain.

Usage:
    breakaway.py BAG --passes breakaway.csv [--ramps breakaway_ramps.csv]
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

ERPM_GAIN = 3940.0      # speed_to_erpm_gain in vesc.yaml since 2026-12-18
COUNTS_PER_M = 395.2    # tachometer counts per metre: 2026-11-22 tape legs, 1325 counts / 3.353 m
TOPICS = {
    'core': 'vehicle/sensors/core',
    'cmd': 'vehicle/commands/motor/speed',
}


# ----------------------------------------------------------------- reading --

def _extract(key, m):
    if key == 'core':
        return (float(m.state.displacement), float(m.state.speed))
    return (float(m.data),)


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
        k = want[topic]
        rows[k].append((t * 1e-9,) + _extract(k, deserialize_message(data, cls[topic])))
    return rows


def _read_rosbags(bag, want):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    rows = {k: [] for k in TOPICS}
    with AnyReader([Path(bag)]) as r:
        conns = [c for c in r.connections if c.topic in want]
        for c, t, data in r.messages(connections=conns):
            k = want[c.topic]
            rows[k].append((t * 1e-9,) + _extract(k, r.deserialize(data, c.msgtype)))
    return rows


def read_bag(bag, ns):
    """{'core': (n, 3) t, displacement, erpm estimate; 'cmd': (n, 2) t, ERPM}, by receive time.
    rosbag2_py where vesc_msgs is importable (the robot image), otherwise rosbags."""
    p = '/' + ns.strip('/')
    want = {f'{p}/{v}': k for k, v in TOPICS.items()}
    try:
        rows = _read_rosbag2(bag, want)
    except ImportError:
        rows = _read_rosbags(bag, want)
    out = {}
    for k, v in rows.items():
        if not v:
            sys.exit(f'{p}/{TOPICS[k]} is not in the bag')
        a = np.array(v, float)
        out[k] = a[np.argsort(a[:, 0], kind='stable')]
    return out


def read_log(path, kind):
    """Rows of a straight_pass.py (kind 'pass') or speed_ramp.py (kind 'ramp') log."""
    with open(path, newline='') as fh:
        rows = list(csv.DictReader(fh))
    out = []
    for r in rows:
        out.append({
            'label': r['label'],
            'n': r['pass'] if kind == 'pass' else r['ramp'],
            't0': float(r['t_start']), 't1': float(r['t_end']),
            'done': r['completed'] == '1',
            'ramp_s': float(r['ramp_s']) if kind == 'ramp' else None,
            'peak': float(r['peak']) if kind == 'ramp' else float(r['speed']),
            'dir': r['direction'] if kind == 'ramp' else 'fwd',
        })
    return out


# ------------------------------------------------------------- pure logic --

def segments(t, disp, sign, a, b, gap):
    """Motions in [a, b]: runs of counts in direction sign (+1 or -1) whose
    successive count times are at most gap apart. Returns a list of
    (t_first_count, t_last_count, counts). Counts against the direction are
    ignored (a rock-back or hall jitter)."""
    m = (t >= a) & (t <= b)
    idx = np.nonzero(m)[0]
    if len(idx) < 2:
        return []
    tt = t[idx]
    step = np.diff(disp[idx]) * sign
    ev = np.nonzero(step > 0)[0] + 1
    out = []
    for i in ev:
        n = float(step[i - 1])
        if out and tt[i] - out[-1][1] <= gap:
            out[-1] = (out[-1][0], tt[i], out[-1][2] + n)
        else:
            out.append((tt[i], tt[i], n))
    return out


def held(t_cmd, cmd, at):
    """The command in force at time at (zero-order hold); 0 before the first sample."""
    i = np.searchsorted(t_cmd, at, side='right') - 1
    return float(cmd[i]) if i >= 0 else 0.0


def slope(t, disp, a, b):
    """Least-squares counts per second over [a, b]; nan with under 5 samples."""
    m = (t >= a) & (t <= b)
    if m.sum() < 5:
        return math.nan
    tt = t[m] - t[m].mean()
    den = float((tt * tt).sum())
    return float((tt * (disp[m] - disp[m].mean())).sum()) / den if den > 0 else math.nan


def ramp_events(t, disp, t_cmd, cmd, t0, ramp_s, sign, gap=0.5, min_counts=4, after=0.5):
    """start / cont / drop of one ramp, as times and held commands (ERPM).
    Missing events are None. The window runs 1 s past the ramp's end, since the
    wheels can coast after the command reaches zero."""
    t_peak, t_end = t0 + ramp_s, t0 + 2 * ramp_s
    segs = [s for s in segments(t, disp, sign, t0, t_end + 1.0, gap) if s[2] >= min_counts]
    out = {'start': None, 'cont': None, 'drop': None, 'v_after': None, 'n_motions': len(segs)}
    rising = [s for s in segs if s[0] <= t_peak]
    if rising:
        ts = rising[0][0]
        out['start'] = (ts, held(t_cmd, cmd, ts))
        out['v_after'] = slope(t, disp, ts, ts + after) * sign
    at_peak = [s for s in segs if s[0] <= t_peak <= s[1] + gap]
    if at_peak:
        s = at_peak[0]
        out['cont'] = (s[0], held(t_cmd, cmd, s[0]))
        out['drop'] = (s[1], held(t_cmd, cmd, s[1]))
    return out


def pass_events(t, disp, t_cmd, cmd, t0, t1, gap=0.5, min_counts=4, steady=2.0):
    """One fixed-command pass: command plateau (ERPM), start delay, stop, speeds (counts/s)."""
    m = (t_cmd >= t0 - 0.2) & (t_cmd <= t1 + 0.2) & (np.abs(cmd) > 1.0)
    if not m.any():
        return None
    t_on = float(t_cmd[m][0])
    plateau = float(np.median(cmd[m]))
    sign = 1.0 if plateau > 0 else -1.0
    segs = [s for s in segments(t, disp, sign, t_on, t1 + 1.0, gap) if s[2] >= min_counts]
    lo, hi = np.searchsorted(t, [t_on, t1 + 1.0])
    out = {'cmd': plateau, 'counts': float(disp[min(hi, len(disp) - 1)] - disp[lo]) * sign,
           'delay': None, 'stopped_after': None, 'v_steady': None, 'v_peak': None}
    if not segs:
        return out
    out['delay'] = segs[0][0] - t_on
    if segs[-1][1] < t1 - gap:
        out['stopped_after'] = segs[-1][1] - t_on
    else:
        out['v_steady'] = slope(t, disp, t1 - steady, t1) * sign
    win = np.arange(segs[0][0], t1 - 0.2, 0.05)
    if len(win):
        v = (np.interp(win + 0.2, t, disp) - np.interp(win, t, disp)) / 0.2 * sign
        out['v_peak'] = float(v.max())
    return out


# ----------------------------------------------------------------- report --

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--passes', help='straight_pass.py log')
    ap.add_argument('--ramps', help='speed_ramp.py log')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--erpm-gain', type=float, default=ERPM_GAIN,
                    help='speed_to_erpm_gain the bag ran with, for the m/s of a command')
    ap.add_argument('--counts-per-m', type=float, default=COUNTS_PER_M)
    ap.add_argument('--gap', type=float, default=0.5,
                    help='seconds without a count that end a motion')
    ap.add_argument('--min-counts', type=int, default=4,
                    help='counts a motion needs to count (fewer = jitter or play)')
    ap.add_argument('--after', type=float, default=0.5,
                    help='seconds after a ramp start over which its speed is measured')
    args = ap.parse_args()
    if not (args.passes or args.ramps):
        ap.error('give --passes, --ramps or both')

    d = read_bag(args.bag, args.ns)
    t, disp = d['core'][:, 0], d['core'][:, 1]
    t_cmd, cmd = d['cmd'][:, 0], d['cmd'][:, 1]
    cpm, g = args.counts_per_m, args.erpm_gain

    def ms(c):  # counts/s -> m/s
        return c / cpm if c is not None and math.isfinite(c) else None

    def f(x, w, p):
        return f'{x:>{w}.{p}f}' if x is not None and math.isfinite(x) else f'{"-":>{w}}'

    print(f'bag {args.bag}: {d["core"].shape[0]} core samples over '
          f'{t[-1] - t[0]:.0f} s; m/s = ERPM / {g:.0f} for commands, counts / {cpm:.1f} '
          f'for the tachometer')

    if args.passes:
        rows = [r for r in read_log(args.passes, 'pass') if r['t0'] >= t[0] and r['t1'] <= t[-1]]
        print(f'\nFixed passes ({len(rows)} in the bag; delay = first command -> first motion)')
        hdr = (f'{"pass":>10} {"done":>4} {"cmd ERPM":>8} {"cmd m/s":>7} {"counts":>6} '
               f'{"delay s":>7} {"stop s":>6} {"v_steady":>8} {"v_peak":>6} {"peak/st":>7}')
        print(hdr + '\n' + '-' * len(hdr))
        for r in rows:
            e = pass_events(t, disp, t_cmd, cmd, r['t0'], r['t1'], args.gap, args.min_counts)
            name = f'{r["label"]} {r["n"]}'
            if e is None:
                print(f'{name:>10} {r["done"]:>4d}  no motor command in the window')
                continue
            vs, vp = ms(e['v_steady']), ms(e['v_peak'])
            print(f'{name:>10} {r["done"]:>4d} {e["cmd"]:8.0f} {e["cmd"] / g:7.3f} '
                  f'{e["counts"]:6.0f} {f(e["delay"], 7, 3)} {f(e["stopped_after"], 6, 2)} '
                  f'{f(vs, 8, 3)} {f(vp, 6, 3)} '
                  f'{f(vp / vs if vs and vp else None, 7, 2)}')

    if args.ramps:
        rows = [r for r in read_log(args.ramps, 'ramp') if r['t0'] >= t[0] and r['t0'] <= t[-1]]
        slope_erpm = [r['peak'] / r['ramp_s'] * g for r in rows if r['ramp_s']]
        print(f'\nRamps ({len(rows)} in the bag; command slope '
              f'{slope_erpm[0] if slope_erpm else math.nan:.0f} ERPM/s; ERPM at each event)')
        hdr = (f'{"ramp":>10} {"dir":>3} {"done":>4} {"start":>6} {"m/s":>6} {"v_after":>7} '
               f'{"cont":>6} {"drop":>6} {"m/s":>6} {"motions":>7}')
        print(hdr + '\n' + '-' * len(hdr))
        res = {'fwd': [], 'rev': []}
        for r in rows:
            sign = -1.0 if r['dir'] == 'rev' else 1.0
            e = ramp_events(t, disp, t_cmd, cmd, r['t0'], r['ramp_s'], sign,
                            args.gap, args.min_counts, args.after)
            st = e['start'][1] if e['start'] else None
            co = e['cont'][1] if e['cont'] else None
            dr = e['drop'][1] if e['drop'] else None
            if r['done']:
                res[r['dir']].append((st, co, dr))
            print(f'{r["label"] + " " + r["n"]:>10} {r["dir"]:>3} {r["done"]:>4d} '
                  f'{f(st, 6, 0)} {f(st / g if st is not None else None, 6, 3)} '
                  f'{f(ms(e["v_after"]), 7, 3)} {f(co, 6, 0)} {f(dr, 6, 0)} '
                  f'{f(dr / g if dr is not None else None, 6, 3)} {e["n_motions"]:7d}')
        print('\nsummary over completed ramps (median, range; ERPM)')
        for k, lab in (('fwd', 'forward'), ('rev', 'reverse')):
            for j, ev in enumerate(('start', 'cont', 'drop')):
                v = [x[j] for x in res[k] if x[j] is not None]
                if v:
                    print(f'  {lab:7} {ev:5}: {np.median(v):6.0f}  ({min(v):.0f} .. {max(v):.0f}, '
                          f'n={len(v)})  = {np.median(v) / g:.3f} m/s')


if __name__ == '__main__':
    main()
