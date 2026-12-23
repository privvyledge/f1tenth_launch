#!/usr/bin/env python3
"""Draw the steering and speed calibration charts from a fit_actuators.py dump.

Consumes the `.samples.npz` files that `fit_actuators.py --dump-samples` writes,
plus its `--json` report, and renders:

  --chart steer   commanded servo position against the road-wheel angle the car
                  actually achieved, with the fitted map and the configured map
                  drawn over it.
  --chart speed   measured ERPM against each ERPM-independent ground-speed
                  reference, with each fitted gain and the configured gain.

Why a separate script: `fit_actuators.py` is the tool the vehicle's calibration
record depends on, and it must stay importable on the robot without matplotlib.
It also must stay one job. It emits the samples it scored; this draws them.

Why it draws the *scored* samples rather than re-reading the bag: the fit
applies an actuation lag, a settling window, a dropout mask and a saturation
mask before it solves anything. A chart that re-derives those independently
will disagree with the numbers it is captioned with, and the disagreement is
invisible.

Two things the steering chart deliberately shows rather than hides:

  * excluded samples are drawn faint, not dropped, so servo saturation reads as
    a wall of points at the bound instead of an empty margin;
  * the configured map is drawn as a line even where no sample supports it, so
    the extrapolated part of the calibration is visibly extrapolated.

Usage:
  plot_actuators.py --chart steer --out FIG.png DUMP.npz [DUMP.npz ...]
  plot_actuators.py --chart speed --out FIG.png DUMP.npz
"""
import argparse
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Deck theme (docs/presentation/theme/f1tenth.css), matching plot_rates.py.
FG = "#14181d"
MUTED = "#5a6572"
RULE = "#d4dae1"
ACCENT = "#b3282d"          # FSU garnet -- the configured map
OK = "#1c7c46"

# Per-bag scatter colours, in argument order.
BAG_COLOURS = ["#2b6cb0", OK, "#8c5bb0", "#b07d2b"]

# The configured map comes from the dump, which carries the values its fit was
# scored against. These are for dumps written before it did; the car ran them then.
CFG_STEER_GAIN = -1.1448
CFG_STEER_OFFSET = 0.56
CFG_SPEED_GAIN = 3750.0
CFG_SERVO_MIN = 0.08
CFG_SERVO_MAX = 0.92


def load(path):
    d = np.load(path, allow_pickle=False)
    return {k: d[k] for k in d.files}


def implied_angle(psi_dot, v, wheelbase, v_min):
    """Road-wheel angle implied by the measured yaw rate, where v supports it.

    Inverts the kinematic bicycle model the fit uses forwards. Below `v_min` the
    inversion divides by a speed too small to trust and the angle blows up, so
    those samples are returned as NaN and simply do not plot -- they are not
    evidence about the steering map at any speed.
    """
    with np.errstate(divide="ignore", invalid="ignore"):
        delta = np.arctan(psi_dot * wheelbase / v)
    return np.where(np.abs(v) >= v_min, delta, np.nan)


def chart_steer(dumps, args):
    fig, ax = plt.subplots(figsize=(9.0, 4.6), dpi=200)

    for i, (path, d) in enumerate(dumps):
        colour = BAG_COLOURS[i % len(BAG_COLOURS)]
        name = str(d["bag"])
        keep = d["keep"].astype(bool)
        servo = d["servo_s"]
        delta = implied_angle(d["psi_s"], d["v_s"], args.wheelbase, args.v_min)
        shown = np.isfinite(delta)

        ax.scatter(servo[shown & ~keep], delta[shown & ~keep], s=1.5,
                   color=colour, alpha=0.10, linewidths=0, zorder=2)
        ax.scatter(servo[shown & keep], delta[shown & keep], s=1.5,
                   color=colour, alpha=0.35, linewidths=0, zorder=3,
                   label=f"{name}  (n={int((shown & keep).sum())})")

        a, s0 = float(d["fit_a"]), float(d["fit_s0"])
        xs = np.linspace(servo[shown].min(), servo[shown].max(), 200)
        ax.plot(xs, a * (xs - s0), color=colour, linewidth=1.6, zorder=5)

    # The configured map, over the full mechanical travel.
    xs = np.linspace(CFG_SERVO_MIN, CFG_SERVO_MAX, 200)
    for gain, offset in sorted({(float(d.get("cfg_steer_gain", CFG_STEER_GAIN)),
                                 float(d.get("cfg_steer_offset", CFG_STEER_OFFSET)))
                                for _, d in dumps}):
        ax.plot(xs, (xs - offset) / gain, color=ACCENT,
                linewidth=1.8, linestyle="--", zorder=6,
                label=f"configured  (gain {gain}, offset {offset})")
        ax.axvline(offset, color=RULE, linewidth=0.9, linestyle=":", zorder=1)

    for bound, tag in ((CFG_SERVO_MIN, "servo_min"), (CFG_SERVO_MAX, "servo_max")):
        ax.axvline(bound, color=RULE, linewidth=0.9, zorder=1)
        ax.annotate(tag, (bound, ax.get_ylim()[1]), fontsize=7, color=MUTED,
                    ha="center", va="bottom")
    ax.axhline(0, color=RULE, linewidth=0.9, zorder=1)

    ax.set_xlabel("servo position command (lagged), servo units", fontsize=9, color=FG)
    ax.set_ylabel("achieved road-wheel angle, rad\n(from measured yaw rate)",
                  fontsize=9, color=FG)
    _frame(ax, args.title)
    _save(fig, args.out)


def chart_speed(dumps, args):
    if len(dumps) != 1:
        sys.exit("--chart speed takes exactly one dump; the references are the series")
    _, d = dumps[0]
    erpm = d["erpm_meas"]
    primary = str(d["primary_speed_ref"])
    refs = sorted({k[len("speed_"):-len("_v")] for k in d if
                   k.startswith("speed_") and k.endswith("_v")})
    if not refs:
        sys.exit("dump carries no speed reference samples")

    fig, ax = plt.subplots(figsize=(9.0, 4.6), dpi=200)
    for i, name in enumerate(refs):
        colour = BAG_COLOURS[i % len(BAG_COLOURS)]
        v = d[f"speed_{name}_v"]
        mask = d[f"speed_{name}_mask"].astype(bool)
        star = " (primary)" if name == primary else ""
        ax.scatter(v[mask], erpm[mask], s=2.0, color=colour, alpha=0.30,
                   linewidths=0, zorder=3)
        # Same least squares on the same masked samples that fit_actuators.py
        # solved -- identical by construction, not an independent re-fit. The
        # dump carries the samples rather than the coefficients precisely so
        # the drawn line cannot drift from the reported gain.
        g, o = np.polyfit(v[mask], erpm[mask], 1)
        xs = np.linspace(v[mask].min(), v[mask].max(), 100)
        ax.plot(xs, g * xs + o, color=colour, linewidth=1.6, zorder=5,
                label=f"{name}{star}: {g:.0f} erpm per m/s")

    # Span the measured range, not [0, max]: anchoring at the origin drags the
    # axes over a region no sample covers and shrinks the part being compared to
    # a corner of the plot. Whether the fits pass through the origin is the
    # `speed_to_erpm_offset` column of the report, not something to read off here.
    spans = [d[f"speed_{n}_v"][d[f"speed_{n}_mask"].astype(bool)] for n in refs]
    xs = np.array([float(min(x.min() for x in spans)),
                   float(max(x.max() for x in spans))])
    gain = float(d.get("cfg_speed_gain", CFG_SPEED_GAIN))
    ax.plot(xs, gain * xs, color=ACCENT, linewidth=1.8, linestyle="--",
            zorder=6, label=f"configured: {gain:.0f} erpm per m/s")

    ax.set_xlabel("ground speed reference, m/s", fontsize=9, color=FG)
    ax.set_ylabel("measured ERPM (vehicle/sensors/core)", fontsize=9, color=FG)
    _frame(ax, args.title)
    _save(fig, args.out)


def _frame(ax, title):
    ax.tick_params(axis="both", labelsize=8, colors=MUTED)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.spines["left"].set_color(RULE)
    ax.spines["bottom"].set_color(RULE)
    ax.grid(True, color=RULE, linewidth=0.5, alpha=0.7)
    ax.set_axisbelow(True)
    if title:
        ax.set_title(title, fontsize=10.5, color=FG, loc="left", pad=10)
    leg = ax.legend(fontsize=8, frameon=False, labelcolor=FG, loc="best",
                    markerscale=6)
    for h in leg.legend_handles:
        try:
            h.set_alpha(1.0)
        except AttributeError:
            pass


def _save(fig, out):
    fig.savefig(out, bbox_inches="tight", facecolor="white")
    print(f"wrote {out}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dumps", nargs="+", metavar="DUMP.npz")
    ap.add_argument("--chart", required=True, choices=["steer", "speed"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--title", default=None)
    ap.add_argument("--wheelbase", type=float, default=0.256,
                    help="must match the value fit_actuators.py was run with")
    ap.add_argument("--v-min", type=float, default=0.30,
                    help="m/s below which the yaw rate does not constrain the "
                         "steering angle; those samples are not drawn")
    args = ap.parse_args()

    dumps = [(p, load(p)) for p in args.dumps]
    if args.chart == "steer":
        chart_steer(dumps, args)
    else:
        chart_speed(dumps, args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
