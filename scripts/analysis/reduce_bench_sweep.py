#!/usr/bin/env python3
"""Reduce Stage 0 bench-sweep readings into slopes, travel, gain and toe.

Two input forms.

**Photo angles** (``--angles angles.csv``), written by ``bench_photo_angles.py``:
columns ``servo,fl_deg,fr_deg`` (others ignored), one row per photo, servo
values may repeat. Each angle is relative to a chassis strip and carries its
ruler's unknown mounting offset.

**Tape readings** (positional CSV), the original method in
scripts/live_runs/BENCH_SWEEP_SHEET.md: a straightedge taped flat to the outer
face of each wheel, two marks on it ``d`` mm apart measured perpendicular to a
baseline along the car's left side, angle ``atan((rear - front) / d)``.
Columns ``label,fl_front,fl_rear,fr_front,fr_rear``; ``label`` is a servo value
or the literal ``rear`` (exactly one row, the two fixed rear wheels measured the
same way, which defines zero). All offsets in millimetres.

What each output needs:

* **Per-wheel** slope, travel limits (where the wheel stops following the
  servo), left/right asymmetry and repeatability are all invariant to a
  constant per-wheel mounting offset, so they need no zero. Each wheel is
  fitted on its own, so each wheel's offset cancels independently.
* The **combined** single-track angle, the gain and toe need each wheel's zero.
  The tape form gets it from the ``rear`` row. The photo form gets it from
  ``--s0``: the servo value at which the car drives straight, measured by
  driving. Each wheel's angle at ``s0`` is then defined as zero.

Angles are positive when the wheel's front points LEFT (REP-103); with this
car's negative steering gain, low servo values are LEFT.

Usage:
    python3 reduce_bench_sweep.py --angles angles.csv --s0 0.556
    python3 reduce_bench_sweep.py readings.csv --d 250 --wheelbase 0.256
"""

import argparse
import csv
import math
import statistics
import sys

# The in-motion Stage 2 result these bench numbers are meant to be compared
# against: mean of mapping_drive_170025 and figure8_172338, the two bags that
# turn both directions and never touch the servo clamp.
INMOTION_A = -0.87355   # rad per servo unit
INMOTION_S0 = 0.56005   # servo value at zero road-wheel angle

# A segment counts as "past the stop" when the wheel follows the servo at less
# than this fraction of the central slope.
FLAT_FRACTION = 0.3


def angle_from_offsets(front_mm, rear_mm, d_mm):
    """Wheel angle relative to the baseline, radians, positive = left."""
    return math.atan((rear_mm - front_mm) / d_mm)


def bicycle_angle(delta_l, delta_r, wheelbase):
    """Single-track equivalent of two road-wheel angles.

    Exact Ackermann relation: both wheels share a turn centre, so the
    single-track angle is the one whose radius is the mean of the two wheel
    radii.  Falls back to the plain mean near zero, where the radii diverge.
    """
    if abs(delta_l) < 1e-6 or abs(delta_r) < 1e-6:
        return 0.5 * (delta_l + delta_r)
    if (delta_l > 0) != (delta_r > 0):
        # wheels point opposite ways (pure toe, no net steer)
        return 0.5 * (delta_l + delta_r)
    r_l = wheelbase / math.tan(delta_l)
    r_r = wheelbase / math.tan(delta_r)
    return math.atan(wheelbase / (0.5 * (r_l + r_r)))


def linfit(xs, ys):
    """Least-squares y = m*x + c.  Returns (m, c, rms_residual, n)."""
    n = len(xs)
    if n < 2:
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    m = sxy / sxx
    c = my - m * mx
    rms = math.sqrt(sum((y - (m * x + c)) ** 2 for x, y in zip(xs, ys)) / n)
    return m, c, rms, n


def interp(xs, ys, x):
    """Piecewise-linear interpolation on sorted xs; None outside the range."""
    if not xs or x < xs[0] or x > xs[-1]:
        return None
    for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
        if x0 <= x <= x1:
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return ys[-1]


# ------------------------------------------------------------------ input ----
def read_angles(path):
    """Photo form -> [(servo, fl_rad, fr_rad)]."""
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            rows.append((float(r['servo']), math.radians(float(r['fl_deg'])),
                         math.radians(float(r['fr_deg']))))
    if not rows:
        sys.exit(f'no rows in {path}')
    return rows


def read_tape(path, d):
    """Tape form -> ([(servo, fl_rad, fr_rad)] relative to the rear wheels, rear spread deg)."""
    rear, raw = None, []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = next(csv.reader([line]))
            if len(parts) < 5:
                print(f'skipping short row: {line}', file=sys.stderr)
                continue
            vals = [float(p) for p in parts[1:5]]
            if parts[0].strip().lower() == 'rear':
                rear = vals
            else:
                raw.append((float(parts[0]), vals))
    if rear is None:
        sys.exit('no "rear" reference row found -- it defines zero')
    if not raw:
        sys.exit('no servo rows found')
    rl = angle_from_offsets(rear[0], rear[1], d)
    rr = angle_from_offsets(rear[2], rear[3], d)
    ref = 0.5 * (rl + rr)
    rows = [(s, angle_from_offsets(v[0], v[1], d) - ref,
             angle_from_offsets(v[2], v[3], d) - ref) for s, v in raw]
    return rows, math.degrees(ref), math.degrees(abs(rl - rr))


# -------------------------------------------------------------- per wheel ----
def per_wheel(name, pts, centre):
    """Analyse one wheel: pts = [(servo, angle_rad)], possibly repeated servos.

    Returns a dict with the averaged curve, the linear region and its fit.
    """
    groups = {}
    for s, a in pts:
        groups.setdefault(round(s, 4), []).append(a)
    us = sorted(groups)
    ua = [statistics.fmean(groups[s]) for s in us]
    spreads = {s: max(v) - min(v) for s, v in groups.items() if len(v) > 1}

    out = {'name': name, 'servo': us, 'angle': ua, 'lo': us[0], 'hi': us[-1],
           'lo_stop': None, 'hi_stop': None, 'spreads': spreads}
    if len(us) < 3:
        out['fit'] = linfit([s for s, _ in pts], [a for _, a in pts])
        return out

    seg = [((us[i] + us[i + 1]) / 2, (ua[i + 1] - ua[i]) / (us[i + 1] - us[i]))
           for i in range(len(us) - 1)]
    span = us[-1] - us[0]
    core = [m for mid, m in seg if abs(mid - centre) <= 0.25 * span] or [m for _, m in seg]
    m0 = statistics.median(core)
    flat = [abs(m) < FLAT_FRACTION * abs(m0) for _, m in seg]

    # Walk outward from the centre segment; the first flat segment on each side
    # means the wheel has reached its stop. The stop itself can lie anywhere in
    # the next segment inward (that one may move only part of the way), so the
    # linear region starts one point further in, and the stop is estimated
    # where the side's line meets the plateau.
    ic = min(range(len(seg)), key=lambda i: abs(seg[i][0] - centre))
    lo_i, hi_i = 0, len(us) - 1
    lo_flat = hi_flat = None
    for i in range(ic, -1, -1):
        if flat[i]:
            lo_flat, lo_i = i, min(i + 2, ic)
            break
    for i in range(ic, len(seg)):
        if flat[i]:
            hi_flat, hi_i = i, max(i - 1, ic + 1)
            break
    out['lin_lo'], out['lin_hi'] = us[lo_i], us[hi_i]
    lin = [(s, a) for s, a in pts if out['lin_lo'] <= s <= out['lin_hi']]
    out['fit'] = linfit([s for s, _ in lin], [a for _, a in lin])
    for side, keep in (('left', lambda s: s <= centre), ('right', lambda s: s >= centre)):
        sub = [(s, a) for s, a in lin if keep(s)]
        out[side] = linfit([s for s, _ in sub], [a for _, a in sub]) if len(sub) >= 2 else None
    # A single wheel's angle is not linear in servo (Ackermann), so extend only
    # the two moving points nearest the stop, not the whole side's fit.
    for key, fi, plateau, near in (
            ('lo_stop', lo_flat, ua[:(lo_flat or 0) + 2], (lo_i, lo_i + 1)),
            ('hi_stop', hi_flat, ua[(hi_flat or 0):], (hi_i, hi_i - 1))):
        if fi is None:
            continue
        a_stop = statistics.fmean(plateau)
        i0, i1 = near
        m = (ua[i1] - ua[i0]) / (us[i1] - us[i0])
        out[key] = (us[i0] + (a_stop - ua[i0]) / m if m else us[i0], a_stop)
    return out


def report_wheel(w, s0):
    print(f'\n[{w["name"]}]  tested servo {w["lo"]:.4f} .. {w["hi"]:.4f}, '
          f'{len(w["servo"])} distinct values')
    f = w['fit']
    if f is None:
        print('  not enough points to fit')
        return
    print(f'  slope (linear region {w.get("lin_lo", w["lo"]):.4f}..{w.get("lin_hi", w["hi"]):.4f}): '
          f'{f[0]:+.4f} rad/servo = {math.degrees(f[0]) / 100:+.3f} deg per 0.01 servo, '
          f'RMS {math.degrees(f[2]):.2f} deg, n={f[3]}')
    for side, role in (('left', 'LEFT turns'), ('right', 'RIGHT turns')):
        g = w.get(side)
        if g:
            print(f'  {role:>11}: {g[0]:+.4f} rad/servo (n={g[3]})')
    zero = interp(w['servo'], w['angle'], s0) if s0 is not None else None
    for end, key, label in (('low', 'lo_stop', 'LEFT'), ('high', 'hi_stop', 'RIGHT')):
        stop = w[key]
        if stop:
            a_stop = stop[1]
            txt = f'stop at about servo {stop[0]:.4f}'
        else:
            edge = w['lo'] if end == 'low' else w['hi']
            a_stop = w['angle'][0 if end == 'low' else -1]
            txt = f'still moving at the {end}est tested servo {edge:.4f} (no stop reached)'
        rel = f', {math.degrees(a_stop - zero):+.2f} deg from s0' if zero is not None else ''
        print(f'  {label:>5} end: {txt}{rel}')
    if w['spreads']:
        worst = max(w['spreads'].items(), key=lambda kv: kv[1])
        print(f'  repeatability: worst spread {math.degrees(worst[1]):.2f} deg at servo '
              f'{worst[0]:.4f} over {len(w["spreads"])} repeated values'
              + ('   <-- ruler moved or backlash; check before trusting the slope'
                 if math.degrees(worst[1]) > 0.5 else ''))


# --------------------------------------------------------------- combined ----
def combined(rows, wheelbase, zero_fl, zero_fr, lin_lo, lin_hi, zero_note):
    print(f'\n--- combined single-track angle ({zero_note}) ---')
    print(f'{"servo":>7} {"dFL deg":>9} {"dFR deg":>9} {"d_eff deg":>10} '
          f'{"d_eff rad":>10} {"toe deg":>9}')
    print('-' * 60)
    table = []
    for servo, fl, fr in sorted(rows):
        d_fl, d_fr = fl - zero_fl, fr - zero_fr
        d_eff = bicycle_angle(d_fl, d_fr, wheelbase)
        table.append((servo, d_fl, d_fr, d_eff, d_fl - d_fr))
        print(f'{servo:7.4f} {math.degrees(d_fl):9.2f} {math.degrees(d_fr):9.2f} '
              f'{math.degrees(d_eff):10.2f} {d_eff:10.4f} {math.degrees(d_fl - d_fr):9.2f}')
    lin = [r for r in table if lin_lo <= r[0] <= lin_hi]
    fit = linfit([r[0] for r in lin], [r[3] for r in lin])
    if fit is None:
        print('not enough distinct servo values in the linear region to fit')
        return None
    a, c, rms, n = fit
    s0 = -c / a
    print(f'\nfit over the linear region {lin_lo:.4f}..{lin_hi:.4f}: '
          f'delta = a * (servo - s0)')
    print(f'a  = {a:+.4f} rad per servo unit   ({n} points, residual RMS '
          f'{math.degrees(rms):.2f} deg)')
    print(f'=> steering_angle_to_servo_gain   = {1.0 / a:+.4f}   (configured -1.1448)')
    print(f'   s0 from this fit {s0:.4f}')
    sides = {}
    for name, keep in (('left', lambda d: d > 0.02), ('right', lambda d: d < -0.02)):
        sub = [r for r in lin if keep(r[3])]
        sides[name] = linfit([r[0] for r in sub], [r[3] for r in sub]) if len(sub) >= 2 else None
        print(f'  {name:>5} turns: ' + (f'a = {sides[name][0]:+.4f} rad/servo ({sides[name][3]} points)'
                                       if sides[name] else 'too few points'))
    if sides['left'] and sides['right']:
        print(f'  asymmetry {100 * (sides["left"][0] / sides["right"][0] - 1):+.1f} % '
              f'(positive = more rad per servo unit to the left)')
    print(f'in-motion Stage 2 for comparison: a = {INMOTION_A:+.4f}, s0 = {INMOTION_S0:.4f};'
          f' bench/in-motion slope ratio {a / INMOTION_A:.4f}')
    return table, a, s0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='?', help='tape readings CSV')
    ap.add_argument('--angles', help='photo angles CSV from bench_photo_angles.py')
    ap.add_argument('--d', type=float, help='tape form: mark spacing on the straightedge, mm')
    ap.add_argument('--s0', type=float, default=None,
                    help='servo value at which the car drives straight (measured by '
                         'driving); defines each wheel\'s zero in the photo form')
    ap.add_argument('--wheelbase', type=float, default=0.256,
                    help='measured wheelbase in metres (default: 0.256)')
    ap.add_argument('--margin', type=float, default=0.01,
                    help='servo units to stay inside a measured stop when suggesting '
                         'servo_min/servo_max (default: 0.01)')
    args = ap.parse_args()

    if args.angles:
        rows = read_angles(args.angles)
        print(f'photo form: {len(rows)} photos, angles relative to the chassis strip')
    elif args.csv:
        if args.d is None:
            sys.exit('the tape form needs --d')
        rows, ref, spread = read_tape(args.csv, args.d)
        print(f'tape form: baseline reference from rear wheels {ref:+.2f} deg '
              f'(L/R disagree by {spread:.2f} deg)')
        if spread > 1.0:
            print('  WARNING: rear wheels disagree by more than 1 deg -- check the '
                  'straightedge seating or the rear axle before trusting anything below.')
    else:
        sys.exit('pass --angles <csv> or a tape readings CSV')

    centre = args.s0 if args.s0 is not None else statistics.median(r[0] for r in rows)
    print(f'wheelbase {args.wheelbase:.4f} m; centre for left/right split {centre:.4f}'
          + ('' if args.s0 is not None else ' (median servo; pass --s0 for the driven value)'))

    print('\n--- per wheel (mounting offset cancels) ---')
    wl = per_wheel('front LEFT wheel', [(s, a) for s, a, _ in rows], centre)
    wr = per_wheel('front RIGHT wheel', [(s, b) for s, _, b in rows], centre)
    for w in (wl, wr):
        report_wheel(w, args.s0)
    # Ackermann geometry turns the inner wheel more, so compare like with like:
    # the left wheel is the inner wheel in a left turn, the right wheel in a
    # right turn. A symmetric linkage gives matching inner and outer slopes.
    if all(w.get(s) for w in (wl, wr) for s in ('left', 'right')):
        inner = wl['left'][0] / wr['right'][0]
        outer = wr['left'][0] / wl['right'][0]
        print(f'\nleft-turn / right-turn slope: inner wheel {inner:.4f}, outer wheel '
              f'{outer:.4f}  (1.0 = symmetric; >1 = steers more per servo unit to the left)')

    lin_lo = max(wl.get('lin_lo', wl['lo']), wr.get('lin_lo', wr['lo']))
    lin_hi = min(wl.get('lin_hi', wl['hi']), wr.get('lin_hi', wr['hi']))

    if args.angles:
        if args.s0 is None:
            print('\n(combined angle, gain and toe skipped: pass --s0 to define each '
                  'wheel\'s zero)')
            return
        zf = interp(wl['servo'], wl['angle'], args.s0)
        zr = interp(wr['servo'], wr['angle'], args.s0)
        if zf is None or zr is None:
            sys.exit(f'--s0 {args.s0} is outside the tested servo range')
        res = combined(rows, args.wheelbase, zf, zr, lin_lo, lin_hi,
                       f'each wheel zeroed at the driven s0 = {args.s0:.4f}; toe at s0 is 0 '
                       'by construction, so toe below is the CHANGE from s0')
    else:
        res = combined(rows, args.wheelbase, 0.0, 0.0, lin_lo, lin_hi,
                       'zeroed on the rear wheels')
    if res is None:
        return
    table, a, s0_fit = res

    print('\n--- usable travel (the first wheel to stop limits the side) ---')
    lo = [w['lo_stop'][0] for w in (wl, wr) if w['lo_stop']]
    hi = [w['hi_stop'][0] for w in (wl, wr) if w['hi_stop']]
    lo_stop = max(lo) if lo else None
    hi_stop = min(hi) if hi else None
    ref = args.s0 if args.s0 is not None else s0_fit
    for label, stop, inward, edge in (('LEFT  (low servo)', lo_stop, +args.margin, table[0]),
                                      ('RIGHT (high servo)', hi_stop, -args.margin, table[-1])):
        if stop is None:
            print(f'{label}: no stop reached; the sweep ended at {edge[0]:.4f} '
                  f'({math.degrees(edge[3]):+.2f} deg) -- travel extends further')
            continue
        safe = stop + inward
        d_stop, d_safe = a * (stop - ref), a * (safe - ref)
        print(f'{label}: stop at about servo {stop:.4f} ({math.degrees(d_stop):+.2f} deg); '
              f'suggested {"servo_min" if inward > 0 else "servo_max"} = {safe:.4f} '
              f'-> about {math.degrees(d_safe):+.2f} deg ({d_safe:+.4f} rad)')
    print('Configured today: servo_min 0.08, servo_max 0.92, max_steering 0.314 rad '
          '(symmetric).')

    toes = [r[4] for r in table]
    print('\n--- toe ---')
    if not args.angles:
        near = min(table, key=lambda r: abs(r[0] - s0_fit))
        print(f'at the servo value nearest zero-steer ({near[0]:.4f}): '
              f'{math.degrees(near[4]):+.2f} deg '
              f'({"toe-out" if near[4] > 0 else "toe-in"})')
    print(f'across the sweep: min {math.degrees(min(toes)):+.2f} deg, '
          f'max {math.degrees(max(toes)):+.2f} deg')


if __name__ == '__main__':
    main()
