#!/usr/bin/env python3
"""Speed-path timing from wheels-up ERPM bags: command -> wheel, and estimate vs wheel.

Two kinds of bag, both recording only ``vehicle/commands/motor/speed`` and
``vehicle/sensors/core``:

* **step bags** (``wheelsup.sh``): bursts of a constant command from rest, with
  publishing stopping between them so the driver's timeout stops the motor.
  Per burst it reports

  - ``first``  ms from the first command to the first tachometer count (the
    transport delay, quantised by the 50 Hz ``sensors/core`` poll);
  - ``t10/t90``  10-90 % rise of tachometer ERPM to the burst's steady value;
  - ``os``     tachometer overshoot. This is the *wheel*, not the estimate;
  - ``est_lag``  the shift of ``state.speed`` that best matches tachometer
    ERPM over the burst's first 0.8 s, for bursts at or above ``--min-erpm``
    (below it the estimate is biased low and the levels disagree anyway).

* **ramp bags** (``--ramp``, ``ramp_run.sh``): one continuous command. It
  reports the best shift of ``state.speed`` behind the tachometer and behind
  the command, over samples where the command is at or above ``--min-erpm``.

Why the tachometer is the reference: it counts hall transitions, so it is
right at any speed, while ``state.speed`` is the VESC speed-tracker PLL. The
speed loop closes on that estimate, so any lag in it shows up as wheel
overshoot, and ``vesc_odom`` (which is ``state.speed / speed_to_erpm_gain``)
carries the same lag into ``ekf_odom``.

Wheels up, the load is a few grams of wheel, so rise and overshoot here bound
the floor case rather than measure it. The transport delay should carry over.

Usage:
    speed_step_lag.py BAG [BAG ...]           # step bags
    speed_step_lag.py --ramp BAG [BAG ...]
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from speed_steps import read_bag  # noqa: E402

GRID_HZ = 200.0


def load(bag, ns):
    """speed_steps.read_bag where vesc_msgs is importable (the robot image);
    otherwise rosbags, which takes message definitions from the mcap itself."""
    try:
        return read_bag(bag, ns)
    except ModuleNotFoundError:
        pass
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    p = f'/{ns.strip("/")}/vehicle'
    raw = {'core': [], 'cmd_erpm': []}
    with AnyReader([Path(bag)]) as r:
        conns = [c for c in r.connections
                 if c.topic in (f'{p}/sensors/core', f'{p}/commands/motor/speed')]
        for c, t, data in r.messages(connections=conns):
            m = r.deserialize(data, c.msgtype)
            if c.topic.endswith('core'):
                raw['core'].append((t * 1e-9, m.state.speed, m.state.displacement))
            else:
                raw['cmd_erpm'].append((t * 1e-9, m.data))
    return {k: np.array(v, float) for k, v in raw.items() if v}


OVERSHOOT_S = 1.0     # overshoot is the peak up to this long after reaching 90 %


def tach_erpm(t, disp, cpr):
    """ERPM from one-sample tachometer differences, stamped at the midpoints."""
    return 0.5 * (t[1:] + t[:-1]), np.diff(disp) / np.diff(t) * 60.0 / cpr


def best_shift(t_grid, ref, f, max_ms=300, step_ms=5):
    """Shift (ms) of signal f that best matches ref on t_grid, and its RMS."""
    best = None
    for ms in range(0, max_ms, step_ms):
        rms = float(np.sqrt(np.mean((f(t_grid + ms / 1000.0) - ref) ** 2)))
        if best is None or rms < best[1]:
            best = (ms, rms)
    return best


def bursts(t_cmd, gap_s=0.2):
    """(start, end) indices of runs of commands separated by > gap_s."""
    starts = np.r_[0, np.where(np.diff(t_cmd) > gap_s)[0] + 1]
    ends = np.r_[starts[1:] - 1, len(t_cmd) - 1]
    return list(zip(starts, ends))


def step_report(bag, d, args):
    tc, vc = d['cmd_erpm'][:, 0], d['cmd_erpm'][:, 1]
    tk, sp, disp = d['core'][:, 0], d['core'][:, 1], d['core'][:, 2]
    tm, te = tach_erpm(tk, disp, args.cpr)
    # Centred 3-sample box for the rise/overshoot numbers (no added lag).
    te_s = np.convolve(te, np.ones(3) / 3, mode='same')

    print(f'\n{bag}')
    print(f'{"cmd":>6} {"first":>6} {"t10":>5} {"t90":>5} {"os":>5} {"tach":>6} {"est":>6} {"est_lag":>8}')
    print(f'{"erpm":>6} {"ms":>6} {"ms":>5} {"ms":>5} {"%":>5} {"ss":>6} {"ss":>6} {"ms":>8}')
    for s, e in bursts(tc):
        t0, t1, cmd = tc[s], tc[e], float(np.median(vc[s:e + 1]))
        steady = (tm > t0 + 3.0) & (tm < t1)
        y_t = float(np.median(te_s[steady]))
        y_m = float(np.median(sp[(tk > t0 + 3.0) & (tk < t1)]))
        rest = disp[max(np.searchsorted(tk, t0) - 1, 0)]
        moved = np.where((tk >= t0) & (np.abs(disp - rest) >= 1))[0]
        first = (tk[moved[0]] - t0) * 1e3 if len(moved) else float('nan')
        post = tm >= t0
        tt, yy = tm[post], te_s[post]
        r10 = np.where(yy >= 0.1 * y_t)[0]
        r90 = np.where(yy >= 0.9 * y_t)[0]
        t10 = (tt[r10[0]] - t0) * 1e3 if len(r10) else float('nan')
        t90 = (tt[r90[0]] - t0) * 1e3 if len(r90) else float('nan')
        os_ = ((float(np.max(yy[tt <= tt[r90[0]] + OVERSHOOT_S])) - y_t) / y_t * 100
               if len(r90) else float('nan'))
        lag = ''
        if cmd >= args.min_erpm:
            g = np.arange(t0, t0 + 0.8, 1 / GRID_HZ)
            lag = str(best_shift(g, np.interp(g, tm, te), lambda x: np.interp(x, tk, sp))[0])
        print(f'{cmd:6.0f} {first:6.0f} {t10:5.0f} {t90:5.0f} {os_:5.0f} {y_t:6.0f} {y_m:6.0f} {lag:>8}')


def ramp_report(bag, d, args):
    tc, vc = d['cmd_erpm'][:, 0], d['cmd_erpm'][:, 1]
    tk, sp, disp = d['core'][:, 0], d['core'][:, 1], d['core'][:, 2]
    tm, te = tach_erpm(tk, disp, args.cpr)
    te = np.convolve(te, np.ones(3) / 3, mode='same')
    g = np.arange(max(tc[0], tk[0]) + 1, min(tc[-1], tk[-1]) - 1, 1 / GRID_HZ)
    yc = np.interp(g, tc, vc)
    g, yc = g[yc >= args.min_erpm], yc[yc >= args.min_erpm]
    yt = np.interp(g, tm, te)
    est = lambda x: np.interp(x, tk, sp)  # noqa: E731
    print(f'\n{bag}  ({len(g) / GRID_HZ:.1f} s with command >= {args.min_erpm:.0f} ERPM)')
    for label, ref, f in (('state.speed behind tachometer', yt, est),
                          ('state.speed behind command', yc, est),
                          ('tachometer behind command', yc, lambda x: np.interp(x, tm, te))):
        ms, rms = best_shift(g, ref, f)
        print(f'  {label:<30} {ms:4d} ms   (rms {rms:5.0f} ERPM)')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--ramp', action='store_true', help='continuous-command ramp bags')
    ap.add_argument('--ns', default='gosling1')
    ap.add_argument('--cpr', type=float, default=6.0,
                    help='tachometer counts per electrical revolution')
    ap.add_argument('--min-erpm', type=float, default=1200.0,
                    help='lag fits only above this command (estimate is biased below)')
    args = ap.parse_args()
    for bag in args.bags:
        d = load(bag, args.ns)
        if 'cmd_erpm' not in d:
            print(f'\n{bag}: no motor speed command, skipped')
            continue
        (ramp_report if args.ramp else step_report)(bag, d, args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
