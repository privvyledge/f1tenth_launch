# Hand-back: the four remaining F1 charts, with gosling1 verified

**Written 2026-09-07 13:20 EDT, from the lab, against a live gosling1.** Read
`HANDBACK_charts.md` first — it covers what session 3 built. This one covers only
the four assets that session could not touch, and **every path and topic below was
checked on the machine today**, not carried over from an earlier brief.

Supersedes `BRIEF_charts.md` §2 (paths) and §1 (what the tooling needs).

---

## 0. State of gosling1, as measured

Reachable at `192.168.2.195`, clock correct, **freshly booted — `up 0 min`, no
containers at all** (`docker ps -a` is empty), so nothing is orphaned and nothing
is warm. 745 G free on the NVMe.

`~/bolus_ws/f1tenth_launch.sh` line 22 reads
`IMAGE=privvyledge/f1tenth:humble-devel-09042026`, and that image is present
locally. **This closes the open question from the last hand-back**: slide 0.4's
tag is right as edited, and 08302026/08092026 are commented out below it.

### The staging step every chart below needs

`repo_sync/scripts/analysis/` on the SSD is missing both of the scripts this work
depends on. It currently holds only:

```
bag_stats.py  check_map_frame.py  make_map_frame_bag.py
plot_localization.py  rtabmap_ground_truth.py  verify_map_frame_bag.py
```

So `plot_localization.py` is there (CHART-CLOSURE is fine) but **`fit_actuators.py`
and the new `plot_actuators.py` are not**. Copy them over before starting:

```bash
scp scripts/analysis/{fit_actuators,plot_actuators}.py \
    gosling1:/mnt/f1tenth_ssd/shared_dir/repo_sync/scripts/analysis/
```

Both are committed as of `09ce149`, so the next stage tarball will carry them and
this becomes unnecessary. `repo_sync` is a partial sync, not a clone — `scp` is
the right tool, not `git pull`.

### Running things

The sanctioned container is `~/bolus_ws/f1tenth_launch.sh` (do not hand-build one
— an inspected-and-copied invocation has lost the X11/USB flags before and killed
the RealSense). Inside it, the SSD is at `/mnt/shared_dir`, so every host path
`/mnt/f1tenth_ssd/shared_dir/X` is `/mnt/shared_dir/X`.

None of this work starts a ROS node, opens a device or needs the car, so a
throwaway container is also fine — **but pass `--network host`**, because this
machine cannot initialise iptables' `raw` table and a default-bridge container
will not start:

```bash
docker run --rm --network host -v /mnt/f1tenth_ssd/shared_dir:/mnt/shared_dir \
  privvyledge/f1tenth:humble-devel-09042026 bash -lc '...'
```

Unverified: whether matplotlib is in the image. `plot_localization.py` has always
run there, so it almost certainly is; `plot_actuators.py` needs the same.

---

## 1. CHART-STEER — unblocked, run it

Everything it needs is present and checked.

| Bag | Size | Duration | VSLAM |
|---|---|---|---|
| `bags/20260901/armA_loop2_214423` | 47 M | 104.8 s | 3145 msgs = **30.0 Hz** |
| `bags/20260901/armA_steer_sweep_214921` | 70 M | 155.3 s | 4654 msgs = **30.0 Hz** |

Both mcap, both namespaced `/gosling1`, and both carry every topic the fit
requires: `vehicle/commands/servo/position`, `vehicle/commands/motor/speed`,
`vehicle/sensors/core`, `vehicle/sensors/imu/raw`, plus
`visual_slam/tracking/odometry`, `odom/rf2o` and `odometry/local` for the speed
reference and the gyro sign check.

The VSLAM counts above are the bug-272 check done the right way — **by message
count, never by rate**. Both are clean, which is expected: these are the `sysid`
topic set and carry no image streams at all.

**Do not use `armA_loop_212826`.** It is the 27 GB image-starved recording; it is
still on the SSD and still the trap `BRIEF_charts.md` §3 describes.

```bash
B=/mnt/shared_dir/bags/20260901
S=/mnt/shared_dir/repo_sync/scripts/analysis
mkdir -p /mnt/shared_dir/sysid_0907
python3 $S/fit_actuators.py $B/armA_loop2_214423 $B/armA_steer_sweep_214921 \
    --json --dump-samples /mnt/shared_dir/sysid_0907 \
    > /mnt/shared_dir/sysid_0907/fit.json
python3 $S/plot_actuators.py --chart steer \
    --out /mnt/shared_dir/sysid_0907/steer.png \
    /mnt/shared_dir/sysid_0907/*.samples.npz
```

Then copy `steer.png` to `docs/presentation/assets/figures/steer.png`, flip the
`ASSETS.md` row to `DONE`, and delete the card on 9.3 — the build fails if you do
one without the other.

**This is the first real-data run of the `--dump-samples` path.** It was validated
only against synthetic arrays (`vesc_msgs` is not installable on the workstation,
so `analyse()` could not be run there at all). If something breaks it will most
likely be in the npz round-trip or the speed-samples plumbing. Two things to read
before trusting the figure:

- the printed `k vs configured` should now be near **0.99**, not 1.22. If it still
  says 1.22 you are running an unstaged copy of `fit_actuators.py`.
- `plot_actuators.py` re-solves the speed line with `np.polyfit` on the same masked
  samples the fit used. It is identical arithmetic by construction, but if the
  drawn gain ever disagrees with `fit.json`, believe the JSON and say so.

## 2. CHART-CLOSURE — unblocked, but the paths in the brief are wrong

`plot_localization.py` is already staged. Two corrections:

- **The map is not under `repo_sync`.** `BRIEF_charts.md` gives
  `data/maps/20260805/rtabmap_2d_final.yaml`, which is a repo-relative path with
  no counterpart on the SSD. The file is at
  **`/mnt/shared_dir/maps/20260805/rtabmap_2d_final.yaml`**.
- **No `--ns` flag exists and none is needed.** The script matches topics by
  suffix, so the `/gosling1/` prefix is handled.

```bash
python3 $S/plot_localization.py /mnt/shared_dir/bags/20260901/armA_loop2_214423 \
    --map /mnt/shared_dir/maps/20260805/rtabmap_2d_final.yaml \
    --out /mnt/shared_dir/sysid_0907/localization/
```

It writes four files: `trajectories.png`, `closure_error.png`, `yaw_drift.png`,
`summary.md`. **`ASSETS.md` registers the target as `closure.png`, which the script
never produces** — decide which of the four the slide actually wants (30_localization
line 117 cards it as "each estimator's error after a loop that returns to start",
i.e. `closure_error.png`) and rename the register row to match. Do not rename the
script's output; other documents reference these names.

One caveat to state on the slide or in its source note: **`armA_loop2` is a
2026-09-01 drive and the map is the 2026-08-05 build.** The closure argument does
not depend on the map — the drive returns to its own start pose, so the drift is
measured against itself and the map is a backdrop. Say so, or a reader will assume
the two are co-registered.

## 3. CHART-NAV2-APPROACH — producible, after a repair

The bag is intact and carries everything needed, but **it cannot be opened as it
stands**.

```
claude_bringup_0827/nav2_drive4/
    nav2_drive4_0.db3     22 M, root-owned, written 2026-08-27 09:27
    (no metadata.yaml)
```

rosbag2 will not read a bag with no `metadata.yaml`. Read directly out of sqlite,
the contents are:

| msgs | topic | type |
|---|---|---|
| 1 | `/goal_pose` | `geometry_msgs/PoseStamped` |
| 1785 | `/cmd_vel` | `geometry_msgs/Twist` |
| 1785 | `/drive` | `AckermannDriveStamped` |
| 2902 | `/vehicle/ackermann_cmd` | `AckermannDriveStamped` |
| 4593 | `/odometry/local` | `nav_msgs/Odometry` |
| 1532 | `/odometry/global` | `nav_msgs/Odometry` |
| 68 | `/amcl_pose` | `PoseWithCovarianceStamped` |
| 87 | `/plan` | `nav_msgs/Path` |
| 6133 / 12 | `/tf`, `/tf_static` | |

153.3 s total, one goal. That is exactly the chart: distance from
`/odometry/local` (or `map→base_link` from `/tf`) to the single `/goal_pose`,
against `/cmd_vel.linear.x`, over time.

**Two traps in that table.** The topics are **not namespaced** — `/odometry/local`,
not `/gosling1/odometry/local`, unlike every 20260901 bag. Any script defaulting to
`--ns /gosling1` will find nothing and report an empty bag rather than an error.
And it is **sqlite3, not mcap**, so `storage_id` must be `sqlite3`.

To repair it — copy first, the source directory is root-owned and reindex writes
into it:

```bash
cp -r /mnt/shared_dir/claude_bringup_0827/nav2_drive4 /mnt/shared_dir/sysid_0907/
ros2 bag reindex /mnt/shared_dir/sysid_0907/nav2_drive4 -s sqlite3
ros2 bag info  /mnt/shared_dir/sysid_0907/nav2_drive4
```

Leave the original untouched — it is the only recording of the run CLAUDE.md's
Nav2 paragraph is built on (10.10 s of commands, 203 of 203 reaching the VESC,
0.379 m short of a 0.25 m tolerance), and several closed bugs rest on it.

**No script exists for this chart.** It has to be written — nothing in
`scripts/analysis/` reads a goal pose. It is a small one: read the goal, read the
pose track, plot two aligned axes. The numbers it produces must agree with the
CLAUDE.md paragraph above, and if they do not, that disagreement is the finding,
not a bug in the plot.

## 4. FIG-MAP-COMPARE — cannot be produced, and should be retired or moved to F2

This is the finding worth the trip. `40_build_map_offline.sh --mode both` needs a
bag with camera images for the RTABMap half. **No such bag exists anywhere on the
SSD.**

Only two bag directories remain, `20260901` and `20260906`. Every bag in both was
recorded with a topic set that carries **zero image or pointcloud topics** — the
20260901 set is the `sysid` bundle, and the four 20260906 bags are LUCIO/MPC drives
(313 / 115 / 121 / 79 s, lidar and odometry only). **The 2026-08-05 mapping bags,
which produced the shipped RTABMap grid, are gone from this machine** — only the
outputs survive, in `maps/20260805/`.

So the comparison the slide asks for is not available:

- SLAM Toolbox alone *could* be run — it needs only `scan` + tf + odom, which
  several bags have.
- RTABMap could not, on any surviving bag.
- Comparing a new SLAM Toolbox grid against the 20260805 RTABMap grid compares
  **two different drives**, which is not the claim 4.x makes, and it walks straight
  into the bug-265 frame trap: those two grids are anchored differently, and a
  plausible-looking offset would be an artifact, not a result.

**Recommendation: retire the row, or reclassify it F2** as "needs a new mapping
drive". If it is re-scoped to F2, one thing must be decided up front: a mapping bag
*must* carry images, and recording images is what starved VSLAM in bug-272. For an
offline map build that is probably acceptable — the map is built from the recording
afterwards, so live VSLAM degrading during the drive does not corrupt it — but that
is an argument to make deliberately, and `topic_sets.sh` has no bundle for it today.
Whoever schedules that drive should add one rather than reaching for `drive`.

---

## 5. Summary for the register

| Asset | Verdict today |
|---|---|
| CHART-STEER | **Run it.** Inputs and tooling verified; staging step in §0. |
| CHART-CLOSURE | **Run it,** with the corrected map path in §2 and a rename decision. |
| CHART-NAV2-APPROACH | **Repair, then write the script.** Bag is complete; `reindex` first. |
| FIG-MAP-COMPARE | **Retire or move to F2.** No input exists and none can be made without a new drive. |

Unrelated but noticed while reading `f1tenth_launch.sh`: it still exports
`CYCLONEDDS_URI=.../cyclonedds_config_static.xml`, the profile CLAUDE.md records
as still carrying the bad `lo`-above-NIC ordering. `10_preflight.sh` should fail on
it. Not this work's problem, but it will bite the next remote-RViz session.
