# Hand-back: offline charts (Phase F1, session 3)

**Written 2026-09-07.** Read `BRIEF_charts.md` for scope and traps, then
`BRIEF_charts_2.md` and `BRIEF_charts_3.md` for what sessions 1 and 2 did. This
records session 3 and is the newest of the four.

---

> **Superseded on the blocker, 2026-09-07 13:20.** Lab access was restored the
> same day and gosling1 was surveyed live: see **`HANDBACK_charts_remaining.md`**,
> which carries verified paths, bag contents and a per-chart verdict. Two things
> below changed: the network blocker is gone, and `FIG-MAP-COMPARE` turns out to
> have no producible input at all. Everything about the tooling (§3, §4) stands.

## 0. Headline: the remaining charts are blocked on the network, not on work

**`BRIEF_charts_3.md` §5 says "nothing left in the queue needs the robot."
That is true on gosling1 and false anywhere else** — the inputs are all on the
gosling1 SSD, and this session ran from a workstation that could not reach it:

```
ssh gosling1  ->  no route to host (192.168.2.195)
```

All three other cars and velox1 were equally unreachable, and no copy of any bag
exists on this machine (checked the repo, the project tree and `~/Downloads`). So
`CHART-CLOSURE`, `CHART-STEER`, `CHART-NAV2-APPROACH` and `FIG-MAP-COMPARE` were
not attempted. **Reword that line in the brief to "needs the bags, therefore the
lab network — but not the car, the battery or the operator."** The distinction
matters: F1 was split out of F2 precisely because it does not need a *driving
session*, and it is easy to read that as not needing the lab at all.

What this session did instead is the one F1 item that needed neither: the
tooling, which `BRIEF_charts.md` calls out as "the reason this is a chat and not
a script run". `CHART-STEER` is now a single command away from existing.

## 1. Build state

Unchanged in count and in overflow; the only slide edit is a stale image tag
(§5).

```
STRICT=1 ./build.sh full md   ->  70 slides, exit 0
./build.sh lab md             ->  43 slides, exit 0
./check_overflow.mjs out/deck_full.md
                              ->  1 overflow, slide 31 "Obstacle detection
                                  pipeline" — pre-existing, perception's
```

## 2. Assets

| Asset | State after this session |
|---|---|
| `CHART-STEER` | **still a card.** Tooling complete and tested; needs the bags. One command, in §3. |
| `CHART-CLOSURE`, `CHART-NAV2-APPROACH`, `FIG-MAP-COMPARE` | still cards, untouched, blocked as above |
| `CHART-SPEED` | **RETIRED** — see §4 |
| `TABLE-PACKAGES` | **RETIRED** — see §4 |
| `CHART-RATES` | already `DONE` (session 2 and the 2026-09-04 build) |

Nothing was flipped to `DONE`, so no card became a build error.

## 3. What changed in `scripts/analysis/`

### `fit_actuators.py`

**`CFG_STEER_GAIN` was stale at −1.4 and is now −1.1448.** This is the item
`BRIEF_charts.md` §3 flagged, and the brief asked to be told what moves:

- It feeds exactly two things: the `k_vs_configured` field, and the
  `(configured …)` annotations the text report prints. **Nothing fitted depends
  on it** — the fit is done in servo units precisely so it inherits no
  configured constant, which is why this was survivable.
- **Every `k_vs_configured` printed before today is against the wrong baseline.**
  `CLAUDE.md` already records this the right way round: the fits were 0.999 and
  0.991 against the configured −1.1448, while the script's own printout said
  "k vs configured 1.22". Any `k` quoted from an older run must be recomputed,
  not carried over. Slide 9.3 quotes 0.999 / 0.991 and is correct as written.
- The JSON now carries a `configured` block (gain, offset, speed gain, servo
  bounds), so a saved report says what it was scored against instead of leaving
  it to a constant in a file that has already drifted once.

**New `--dump-samples DIR`.** Writes `DIR/<bag>.samples.npz`: the yaw-rate times,
the measured yaw rate, the speed reference, the *lagged* servo regressor, the
exclusion mask, measured ERPM, and each speed reference interpolated onto the
core times with its mask. Arrays and four fitted scalars — no matplotlib, no
interpretation. The progress line goes to **stderr**, so `--json --dump-samples`
together still produce clean JSON on stdout.

### `plot_actuators.py` (new)

Draws `--chart steer` and `--chart speed` from those dumps.

Written as a separate script, per the brief. `fit_actuators.py` gained no
plotting branch and no matplotlib import — it must stay importable in the robot
container, and it is the tool the calibration record depends on.

It draws the samples the fit *scored* rather than re-reading the bag, because
the fit applies a lag, a settling window, a dropout mask and a saturation mask
before solving; a chart that re-derives those will disagree with its own caption
and the disagreement is invisible. Two deliberate choices: excluded samples are
drawn faint instead of dropped, so servo saturation reads as a wall of points at
the bound rather than an empty margin; and the configured map is drawn across
the full mechanical travel, so the extrapolated part of the calibration is
visibly extrapolated.

**To produce CHART-STEER**, on gosling1 or anywhere with the bags:

```bash
B=/mnt/f1tenth_ssd/shared_dir/bags/20260901
python3 scripts/analysis/fit_actuators.py \
    $B/armA_loop2_214423 $B/armA_steer_sweep_214921 \
    --json --dump-samples /tmp/sysid > /tmp/sysid/fit.json
python3 scripts/analysis/plot_actuators.py --chart steer \
    --out docs/presentation/assets/figures/steer.png \
    /tmp/sysid/*.samples.npz
```

Then flip the `ASSETS.md` row to `DONE` and replace the card on 9.3 — the build
fails if you do one without the other, by design.

## 4. The two produce-or-retire rows: both retired

**`CHART-SPEED` — retired.** Slide 9.4 already carries the three-reference table
and the ERPM deadband table and is `_class: dense`. The chart the data supports
is ERPM against each ground-speed reference, which restates that table's left
column while omitting the column that actually settles the question — **the tape
run, which exists in no bag and cannot be plotted from one**. It would show the
rf2o/VSLAM disagreement without showing the measurement that resolves it, on a
slide whose whole argument is that the disagreement is not self-resolving.
`plot_actuators.py --chart speed` still exists as a diagnostic; it is just not a
slide.

**`TABLE-PACKAGES` — retired.** Slide 0.4 already names the ten repositories that
matter, with branches, from `f1tenth.repos`. A `ros2 pkg list` dump is a longer
and less informative version of the same slide, needs the container to produce,
and goes stale with the next image.

Both rows existed because plan §4 grouped them with assets that *were* wanted,
not because a slide asked for them. Neither was carded anywhere.

## 5. Pushback and one slide edit

- **`ASSETS.md`'s CHART-STEER row said "add `--save-fig` if absent".** It is not
  a missing flag; `fit_actuators.py` had no plotting code at all, and
  deliberately still has none. Row corrected.
- **Slide 0.4 carried a stale container image tag**, `humble-devel-08302026`.
  The repo's own fleet record (`CLAUDE.md`, 2026-09-04) names
  `humble-devel-09042026` as current and notes that 08302026 was never pushed on
  its own. Updated, with the source note. **Confirmed on the machine 2026-09-07**:
  `~/bolus_ws/f1tenth_launch.sh:22` reads
  `IMAGE=privvyledge/f1tenth:humble-devel-09042026`, with the two older tags
  commented out beneath it. The edit was right.
- **`BRIEF_charts_3.md` §5's "nothing needs the robot"** — see §0.

## 6. Which claims have driven the real car

In the brief's words, and this session added no measurement of any kind:

- **Driven on the real car**: nothing new here. The numbers on 9.3 and 9.4 that
  this session's tooling will illustrate — the 0.999 / 0.991 achieved-over-
  commanded, the 17.45° / 17.47° full-lock, the 0.814 m radius, the three
  fitted ERPM gains and the 5.50 m tape run — all come from the 2026-09-01
  driven bags and are unchanged by anything here.
- **Replay**: none.
- **Bench**: none. `FIG-BENCH-SWEEP` is still unrun.
- **Simulation / synthetic**: **the tooling only.** `solve_steering` was checked
  against synthetic data with a known (a, s₀) and recovers it to 0.02 % in `a`
  and 0.002 servo units in s₀; `apply_lag`'s pure delay was checked to be exact
  to the sample; and the dump/plot path was exercised end to end on a synthetic
  npz written through `dump_samples` itself, so writer and reader are known to
  agree on the schema. **No synthetic number appears anywhere in the deck, and
  none may.** The test lives in the session scratchpad, not the repo — it needs
  no ROS message types and could be committed as a unit test if anyone wants one.

  Full end-to-end validation against a real bag has **not** happened: `vesc_msgs`
  is not installed on this workstation, so `analyse()` cannot be run here at all.
  **The first real run may still find something**, most likely in the npz
  round-trip or in the speed-samples plumbing, which are the parts synthetic data
  exercises least faithfully.

## 7. Still open

- The four blocked assets, and `CHART-LAG` (not F1's — 7.6 and 9.5, needs a step
  response that is in no bag).
- The one-image-stream-plus-cloud run from `BRIEF_charts_3.md` §1.
- `.wolf/buglog.json` still has no entry for the bug-272 mechanism, the
  `publish_realsense_pointcloud` flag correction, or the stale `CFG_STEER_GAIN`.
- Robot-side hygiene in `BRIEF_charts_3.md` §4 stands, unverified this session.
