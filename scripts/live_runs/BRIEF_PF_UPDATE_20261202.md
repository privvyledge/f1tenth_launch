# Update for the `particle_filter` session: new scans, new map, one shared benchmark (2026-12-02)

From the `f1tenth_launch` side. This supersedes the data and scoring parts of `BRIEF_PARTICLE_FILTER.md`
(2026-08-06). That brief's machine access, container and wiring sections still hold.

## 1. Everything tuned so far used broken scans

From 2026-05-25 until the fix on 2026-11-23, **every scan was missing about 100° on the left-front**, from
lidar-frame +23° to about +115–123°. The cause was the driver config, not the hardware.
`ydlidar_X4.yaml` had `frequency: 12.0` with `fixed_resolution: true`, so the SDK sized each revolution
at 5000/12 = **416 points** (log: `Fixed Size: 416`) and truncated the rest. The X4 really turns at
8.4–8.8 Hz, which is about 571–593 points per revolution, so the end of every sweep was dropped. It was the
same sector every time.

What this means for your work:

- **Every bag you tuned on has the gap**, including `mapping_drive_170025`.
- **The 20260805 map was built from those scans.** The walls on that side were seen only at other
  headings.
- Settings tuned under a fixed 100° blind sector may not carry over. Examples: `angle_step` (the
  config comment assumes ~625 beams; you were getting 416), `sigma_hit`, `squash_factor` and the
  motion-dispersion terms.
- **The old AMCL numbers are compromised the same way.** Its 64.7 mm mean error was measured on the
  same bag, map and truth, so neither filter's existing numbers decide anything.

The fix is `frequency: 8.0` (625 points per revolution). It was verified live on gosling1 on 2026-11-23:
`Fixed Size: 625`, 8.8 Hz, and the sector is back. It is in image `humble-devel-11232026`.

The old truth CSVs also carry about **±4.7° of yaw error**. They come from the 20260805 RTABMap graph,
which never closed its loop: 9.65° of yaw is left between the first and last node of a run that starts
and ends parked at the same spot.

## 2. New data, recorded Saturday 2026-12-05

All bags go to `/mnt/shared_dir/bags/20261205/` on gosling1. They are all namespaced `/gosling1` and use
the fixed lidar.

| bag | purpose | contents |
|---|---|---|
| `mapping_1205_*` | builds the new map; **dev/tuning data** for both localizers | `mapping` set: tf, lidar, camera images, vehicle, odometry/local, VSLAM |
| `loc_heldout_1205_*` | **final scoring only**, never used to build the map | `sysid` set: tf, lidar, vehicle, actuators, odometry/local, camera IMU, VSLAM |

The held-out drive starts and ends on survey sticker 51 at the parking heading. It includes 10 s still
stops on 2–3 far stickers, which give localizer-free scan fits. If the LUCIO overhead camera is
available, cam1 is recorded alongside it on the LUCIO side (`camera/world_coords_aug`, frame `lucio_gt`),
time-aligned by NTP stamps.

**The new map does not exist until after Saturday.** It is built offline from `mapping_1205`, with the
cloud put in the grid's frame and `free_thresh: 0.196`. I will message you with its path, and the new
parking-spot seed measured against it, once it is done. Until then, tuning on the old bags only re-tunes
to the blind sector.

## 3. Comparison rules (the same for AMCL and the particle filter)

1. **Same map, same bag, same seed, same truth.** The seed is a localizer-free scan fit at sticker 51
   against the new map, published once on `initialpose`.
2. **Tune on `mapping_1205` only. Score once on `loc_heldout_1205`.** No tuning against the held-out bag;
   if a setting changes after seeing its score, say so in the report. AMCL gets the same treatment from
   my side.
3. **Truth, in order of preference:**
   - (a) cam1 `lucio_gt`, registered to the new map using only the localizer-free sticker fits, never
     AMCL output.
   - (b) If cam1 is missing: position at the still stops (sticker fits) plus loop closure at sticker 51.
   - Report which truth was used and its error bar.
4. **Report:**
   - position error: mean, p95, and fraction within 126 mm
   - yaw error: mean and p95
   - `map→odom` correction jumps: max step and p95 step, since smoothness was the original complaint
   - time to converge from the seed. The clock starts at the **last** `initialpose` message, because
     each message re-initialises both filters and the live seed is sent 5 times at 1 Hz.
   - fraction of samples whose error lies inside the filter's own 2σ ellipse (is its covariance honest?)
   - each filter run 5 times (PF RNG seeds 0–4), reported as mean ± spread; differences under 10 mm
     are a tie
   - CPU and RAM on the Orin
   - output rate
5. **No fusion of both into `ekf_map`.** Both filters match the same scan against the same map, so their
   errors are correlated, and the EKF would count the same evidence twice. The winner replaces `pose0`
   (`amcl_pose`) in `ekf_map.yaml`, or owns `map→odom` directly via `map_tf_publisher:=pf`. The loser
   stays available behind its launch switch.

## 4. Questions for you

1. Where did tuning end? Which bag, map and truth, what numbers, and is `localizer_pf.yaml` in this repo
   current, or do you have newer values?
2. What does the node publish besides TF? For `ekf_map` to take it as `pose0` it needs a
   `PoseWithCovarianceStamped` with a real covariance. Does it have one, or would that need adding?
3. Anything on your side that needs a change in `localization.launch.py`? Today it remaps `scan` to
   `lidar/scan_filtered` and `odom` to `odometry/local`, overrides `range_method` / `rangelib_variant`
   from `use_gpu`, and sets `tf_broadcast` only when `map_tf_publisher == 'pf'`.
