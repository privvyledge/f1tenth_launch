#!/usr/bin/env python3
"""Time how long a cold bring-up takes to produce each key topic and TF edge.

    python3 startup_timing_probe.py --t0 <epoch seconds> --out <csv> [--timeout 240]

Start it BEFORE `ros2 launch`, passing the epoch time the launch is started at
(27_startup_timing.sh does both). For every watched topic it records when the
topic was first advertised and when its first message arrived, both in seconds
after t0; for the TF edges it records the first transform seen on tf. It exits
once everything has been seen, or at --timeout, and writes one CSV row per item.
Items never seen are written with empty times, so a missing topic cannot be
mistaken for a fast one.

Each subscription is destroyed after its first message, so the probe does not
keep pulling camera images over DDS: consuming images and the point cloud
together is what starves the infra stream VSLAM depends on.

Namespace comes from $F1TENTH_NS, else $VEHICLE_NAME (default gosling1); set
F1TENTH_NS='' for a stack launched without the vehicle namespace.
"""
import argparse
import csv
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

TOPICS = [
    "lidar/scan", "lidar/scan_filtered",
    "camera/infra1/image_rect_raw", "camera/infra2/image_rect_raw",
    "camera/color/image_raw", "camera/depth/image_rect_raw",
    "camera/imu", "camera/imu/filtered",
    "vehicle/sensors/core", "vehicle/sensors/imu/raw", "vehicle/vesc_odom",
    "odom/rf2o", "visual_slam/tracking/odometry", "odometry/local",
    "initialpose", "amcl_pose", "odometry/global", "map",
]
TF_EDGES = [("odom", "base_link"), ("map", "odom")]


class Probe(Node):
    def __init__(self, ns, t0):
        super().__init__("startup_timing_probe")
        self.t0 = t0
        self.prefix = f"/{ns}" if ns else ""
        self.rows = {t: {"advertised": None, "first_msg": None} for t in TOPICS}
        self.edges = {e: None for e in TF_EDGES}
        self.subs = {}
        # BEST_EFFORT + VOLATILE matches every publisher; used unless all of a
        # topic's publishers are latched, see discover().
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST)
        self.latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                      history=HistoryPolicy.KEEP_LAST)
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self.tf_sub = self.create_subscription(TFMessage, f"{self.prefix}/tf", self.on_tf, tf_qos)
        self.create_timer(0.2, self.discover)

    def now(self):
        return time.time() - self.t0

    def discover(self):
        types = dict(self.get_topic_names_and_types())
        for t, row in self.rows.items():
            full = f"{self.prefix}/{t}"
            if row["advertised"] is None and full in types:
                row["advertised"] = self.now()
                msg_type = get_message(types[full][0])
                # map and amcl_pose are latched (TRANSIENT_LOCAL) and, parked,
                # published once: a volatile subscriber would never see them.
                pubs = self.get_publishers_info_by_topic(full)
                latched = pubs and all(
                    p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs)
                qos = self.latched_qos if latched else self.qos
                self.subs[t] = self.create_subscription(
                    msg_type, full, lambda _m, t=t: self.on_msg(t), qos)

    def on_msg(self, t):
        if self.rows[t]["first_msg"] is None:
            self.rows[t]["first_msg"] = self.now()
            sub = self.subs.pop(t, None)
            if sub is not None:
                self.destroy_subscription(sub)

    def on_tf(self, msg):
        for tr in msg.transforms:
            e = (tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"))
            if e in self.edges and self.edges[e] is None:
                self.edges[e] = self.now()

    def done(self):
        return (all(r["first_msg"] is not None for r in self.rows.values())
                and all(v is not None for v in self.edges.values()))


def fmt(x):
    return "" if x is None else f"{x:.2f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--t0", type=float, default=None, help="epoch seconds the launch started (default: now)")
    ap.add_argument("--out", required=True, help="CSV to write")
    ap.add_argument("--timeout", type=float, default=240.0, help="seconds after t0 to give up")
    a = ap.parse_args()
    ns = os.environ.get("F1TENTH_NS", os.environ.get("VEHICLE_NAME", "gosling1")).strip("/")
    t0 = a.t0 if a.t0 is not None else time.time()

    rclpy.init()
    node = Probe(ns, t0)
    try:
        while rclpy.ok() and not node.done() and node.now() < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "advertised_s", "first_msg_s"])
        for t, r in node.rows.items():
            w.writerow([t, fmt(r["advertised"]), fmt(r["first_msg"])])
        for (p, c), v in node.edges.items():
            w.writerow([f"tf {p}->{c}", "", fmt(v)])

    print(f"{'item':34s} {'advertised':>10s} {'first msg':>10s}   (s after launch)")
    for t, r in node.rows.items():
        print(f"{t:34s} {fmt(r['advertised']) or '--':>10s} {fmt(r['first_msg']) or '--':>10s}")
    for (p, c), v in node.edges.items():
        print(f"{'tf ' + p + '->' + c:34s} {'':>10s} {fmt(v) or '--':>10s}")
    print(f"wrote {a.out}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
