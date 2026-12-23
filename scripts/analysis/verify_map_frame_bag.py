#!/usr/bin/env python3
"""Verify a derived bag from make_map_frame_bag.py before it is handed over.

    python3 verify_map_frame_bag.py --source <orig> --derived <mapframe> [--map m.yaml]

Checks the things the consumer cannot check for us, and that would be silent
failures on our side:

1. **Stamps are byte-exact.** Every `pose_map` header stamp must equal, sec and
   nanosec, the `odometry/local` stamp it came from, with one message for every
   source message inside the map->odom span and none outside it. The cross-machine
   camera merge is on header stamp, so a re-stamp is the one defect that would
   destroy the deliverable while every plot still looked right.
2. **The two delivered shapes agree.** `pose_map` should equal the composition
   of the delivered `map->odom` with the source `odom->base_link`. If they
   disagree, in position or in yaw, one of them is wrong and the consumer picks a
   coin. A bag with no map->odom fails.
3. **Rate over the whole run** clears their >=20 Hz requirement.
4. **Ordering and monotonicity** — a bag that is written out of order replays
   in a way no one expects.
5. **Covariances are valid**: finite, symmetric and positive semidefinite.
"""

import argparse
import math
import os

import numpy as np
import yaml

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def read(path, topics):
    meta = yaml.safe_load(open(os.path.join(path, "metadata.yaml")))
    info = meta["rosbag2_bagfile_information"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path,
                                     storage_id=info.get("storage_identifier", "mcap")),
           rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while r.has_next():
        topic, data, t = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic])), t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True)
    ap.add_argument("--derived", required=True)
    ap.add_argument("--ns", default=os.environ.get("NS", "gosling1"))
    args = ap.parse_args()
    ns = args.ns
    ok = True

    src = [(m.header.stamp.sec, m.header.stamp.nanosec,
            m.pose.pose.position.x, m.pose.pose.position.y,
            yaw_of(m.pose.pose.orientation))
           for _, m, _ in read(args.source, [f"/{ns}/odometry/local"])]

    der, mo = [], []
    for topic, m, t in read(args.derived, [f"/{ns}/pose_map", f"/{ns}/tf"]):
        if topic.endswith("pose_map"):
            der.append((m.header.stamp.sec, m.header.stamp.nanosec,
                        m.pose.pose.position.x, m.pose.pose.position.y,
                        yaw_of(m.pose.pose.orientation), m.header.frame_id,
                        m.child_frame_id, t, np.asarray(m.pose.covariance).reshape(6, 6)))
        else:
            for tr in m.transforms:
                mo.append((tr.header.stamp.sec * 1_000_000_000 + tr.header.stamp.nanosec,
                           tr.transform.translation.x, tr.transform.translation.y,
                           yaw_of(tr.transform.rotation),
                           tr.header.frame_id.lstrip("/"),
                           tr.child_frame_id.lstrip("/")))

    print(f"source odometry/local : {len(src)}")
    print(f"derived pose_map      : {len(der)}")
    print(f"derived map->odom tf  : {len(mo)}")

    bad_edge = [e for e in mo if (e[4], e[5]) != ("map", "odom")]
    if bad_edge:
        print(f"  FAIL: {len(bad_edge)} tf entries are not map->odom"); ok = False
    else:
        print("  ok: every tf entry is exactly map->odom, nothing else leaked in")

    frames = {(d[5], d[6]) for d in der}
    if frames != {("map", "base_link")}:
        print(f"  FAIL: pose_map frames are {frames}"); ok = False
    else:
        print("  ok: pose_map is map -> base_link (base_link == rear axle)")

    if not mo or not der:
        print("  FAIL: no map->odom or no pose_map, so nothing can be checked")
        print("VERDICT: FAIL")
        return 1
    mo.sort(key=lambda e: e[0])
    t0, t1 = mo[0][0], mo[-1][0]
    total = len(src)
    src = [s for s in src if t0 <= s[0] * 1_000_000_000 + s[1] <= t1]
    print(f"  source messages inside the map->odom span: {len(src)} of {total}")

    # 1. byte-exact stamps
    n = min(len(src), len(der))
    mism = sum(1 for i in range(n) if src[i][0] != der[i][0] or src[i][1] != der[i][1])
    if mism or len(src) != len(der):
        print(f"  FAIL: {mism} stamp mismatches; counts {len(src)} vs {len(der)}")
        ok = False
    else:
        print("  ok: all pose_map stamps identical (sec AND nanosec) to the source")

    # 2. the two shapes agree
    st = np.array([d[0] + d[1] * 1e-9 for d in der])
    if n:
        mt = np.array([e[0] for e in mo])
        dt_ns = np.array([d[0] * 1_000_000_000 + d[1] for d in der[:n]])
        j = np.clip(np.searchsorted(mt, dt_ns, side="right") - 1, 0, len(mt) - 1)
        dx, dy, dth = np.array([mo[k][1:4] for k in j]).T
        sx, sy, sth = np.array([s[2:5] for s in src[:n]]).T
        px, py, pth = np.array([d[2:5] for d in der[:n]]).T
        c, s_ = np.cos(dth), np.sin(dth)
        d = np.hypot(dx + c * sx - s_ * sy - px, dy + s_ * sx + c * sy - py)
        a = dth + sth - pth
        a = np.abs(np.arctan2(np.sin(a), np.cos(a)))
        # not <=, so a NaN fails
        if not (d.max() <= 1e-6 and a.max() <= 1e-6):
            print(f"  FAIL: pose_map and tf disagree by up to {d.max()*1000:.3f} mm, "
                  f"{math.degrees(a.max()):.4f} deg")
            ok = False
        else:
            print(f"  ok: pose_map == tf o odom->base_link (max {d.max()*1e9:.1f} nm, "
                  f"{math.degrees(a.max()):.1e} deg)")

    # 3. rate, 4. ordering
    dt = np.diff(st)
    print(f"  rate: {len(st)/(st[-1]-st[0]):.2f} Hz mean, "
          f"max gap {dt.max()*1000:.1f} ms  (requirement: >= 20 Hz)")
    if (len(st) / (st[-1] - st[0])) < 20:
        print("  FAIL: below the 20 Hz requirement"); ok = False
    if (dt <= 0).any():
        print(f"  FAIL: {(dt<=0).sum()} non-monotonic stamps"); ok = False
    else:
        print("  ok: stamps strictly increasing")

    wt = np.array([d[7] for d in der])
    if (np.diff(wt) < 0).any():
        print("  FAIL: bag write timestamps out of order"); ok = False
    else:
        print("  ok: bag timestamps in order")

    # 5. covariances
    bad = sum(1 for d in der if not np.isfinite(d[8]).all() or not np.allclose(d[8], d[8].T)
              or np.linalg.eigvalsh(d[8])[0] < -1e-9 * max(1.0, np.abs(d[8]).max()))
    if bad:
        print(f"  FAIL: {bad} pose_map covariances are not valid"); ok = False
    else:
        print("  ok: every covariance is finite, symmetric and positive semidefinite")

    print("VERDICT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
