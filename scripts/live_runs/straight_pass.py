#!/usr/bin/env python3
"""Drive constant-speed straight passes on the autonomous `drive` channel.

For the speed staircase and the steering-offset check. Each pass holds one
speed and one steering command for a fixed time, then commands zero. It
publishes AckermannDriveStamped on ``<ns>/drive``, the channel an MPC or Nav2
uses, so every safety layer stays in the loop:

* nothing moves unless the operator HOLDS the autonomous deadman (R1); while it
  is held the mux hands ``drive`` to the car;
* releasing R1 at any moment hands control straight back to the joystick,
  whose centred sticks command zero;
* command_gate still requires the joystick heartbeat.

The operator never touches a keyboard. Passes are started by the deadman
itself: line the car up, hold R1, and the pass starts after ``--arm-hold``
seconds of continuous hold. Let go of R1 after the car stops; the next pass
arms on the next hold. Releasing R1 during a pass aborts it, and the same pass
is offered again.

Run it against an already-running stack (25_drive_session.sh launch). Nothing
else may publish on ``drive``: no MPC, no twist_to_ackermann.

``--servo`` asks for a raw servo value instead of a steering angle. It is
converted with the CONFIGURED gain and offset (which is what ackermann_to_vesc
applies), so the VESC receives exactly that servo value. That lets the car be
driven at a candidate zero-steer offset without editing vesc.yaml or
restarting anything.

Every pass is appended to --log for speed_steps.py.

Usage:
    python3 straight_pass.py --speeds 0.25,0.35,0.5,0.75,1.0 --distance 4.0 \
        --log /mnt/shared_dir/run/passes_1205.csv --label stair
    python3 straight_pass.py --speeds 0.6 --repeat 4 --servo 0.556 --label s0check \
        --log /mnt/shared_dir/run/passes_1205.csv
"""

import argparse
import csv
import os
import signal
import sys
import threading
import time

import rclpy
import rclpy.executors
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy

CFG_GAIN = -1.1448    # steering_angle_to_servo_gain in config/vehicle/vesc.yaml
# steering_angle_to_servo_offset: must match the vesc.yaml the stack loaded
# (0.550 from 2026-12-19, 0.545 from 2026-12-18, 0.56 before that)
CFG_OFFSET = 0.558


class Driver(Node):
    def __init__(self, drive_topic, joy_topic, button, rate):
        super().__init__('straight_pass')
        self._pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.create_subscription(Joy, joy_topic, self._on_joy, qos_profile_sensor_data)
        self._button = button
        self._lock = threading.Lock()
        self._cmd = None          # (speed, steer), or None = publish nothing
        self.held = False
        self.last_joy = 0.0
        self.create_timer(1.0 / rate, self._tick)

    def _on_joy(self, msg):
        self.held = len(msg.buttons) > self._button and msg.buttons[self._button] == 1
        self.last_joy = time.time()

    def _tick(self):
        with self._lock:
            cmd = self._cmd
        if cmd is None:
            return
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.drive.speed, m.drive.steering_angle = cmd
        self._pub.publish(m)

    def set(self, cmd):
        with self._lock:
            self._cmd = cmd


def wait(node, cond, warn_every=10.0):
    """Block until cond() is true, warning if the joystick goes quiet."""
    last_warn = time.time()
    while not cond():
        time.sleep(0.02)
        if time.time() - node.last_joy > 2.0 and time.time() - last_warn > warn_every:
            print('  (no joystick messages for 2 s -- is the controller connected?)', flush=True)
            last_warn = time.time()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ns', default='/gosling1')
    ap.add_argument('--speeds', required=True, help='comma-separated m/s, one pass each')
    ap.add_argument('--repeat', type=int, default=1, help='passes per speed')
    dur = ap.add_mutually_exclusive_group()
    dur.add_argument('--distance', type=float, default=4.0,
                     help='commanded distance per pass, m (duration = distance / speed)')
    dur.add_argument('--duration', type=float, help='seconds per pass instead of --distance')
    st = ap.add_mutually_exclusive_group()
    st.add_argument('--steer', type=float, default=0.0, help='steering angle, rad')
    st.add_argument('--servo', type=float, help='raw servo value to hold instead of --steer')
    ap.add_argument('--deadman-button', type=int, default=10, help='R1 on the DualSense (SDL)')
    ap.add_argument('--arm-hold', type=float, default=1.0,
                    help='seconds of continuous deadman hold before a pass starts')
    ap.add_argument('--max-speed', type=float, default=1.5, help='refuse faster passes')
    ap.add_argument('--max-steer', type=float, default=0.314,
                    help='refuse larger steering angles, rad (hard limit 0.40; left only beyond 0.314)')
    ap.add_argument('--rate', type=float, default=40.0)
    ap.add_argument('--log', required=True)
    ap.add_argument('--label', default='pass')
    args = ap.parse_args()

    speeds = [float(v) for v in args.speeds.split(',')]
    if any(v <= 0 or v > args.max_speed for v in speeds):
        sys.exit(f'speeds must be in (0, {args.max_speed}] m/s')
    steer = (args.servo - CFG_OFFSET) / CFG_GAIN if args.servo is not None else args.steer
    servo = CFG_GAIN * steer + CFG_OFFSET
    if abs(steer) > 0.314 and not 0 < steer <= min(args.max_steer, 0.40):
        sys.exit(f'steering {steer:+.4f} rad is outside the allowed range')

    # SIGTERM (a kill from another shell) must still command zero on the way out.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    ns = args.ns.rstrip('/')
    node = Driver(f'{ns}/drive', f'{ns}/joy', args.deadman_button, args.rate)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    new = not os.path.exists(args.log) or os.path.getsize(args.log) == 0
    fh = open(args.log, 'a', newline='')
    log = csv.writer(fh)
    if new:
        log.writerow(['label', 'pass', 'speed', 'steer_rad', 'servo', 't_start', 't_end',
                      'completed'])

    plan = [v for v in speeds for _ in range(args.repeat)]
    print(f'{len(plan)} passes on {ns}/drive, steering {steer:+.5f} rad (servo {servo:.4f}); '
          f'deadman = button {args.deadman_button} on {ns}/joy', flush=True)
    try:
        i = 0
        while i < len(plan):
            v = plan[i]
            secs = args.duration if args.duration else args.distance / v
            print(f'\npass {i + 1}/{len(plan)}: {v:.2f} m/s for {secs:.1f} s -- '
                  f'line up, then HOLD R1', flush=True)
            wait(node, lambda: not node.held)
            while True:                       # arm: R1 held continuously for arm_hold
                wait(node, lambda: node.held)
                t_arm = time.time()
                while node.held and time.time() - t_arm < args.arm_hold:
                    time.sleep(0.02)
                if node.held:
                    break
            t0 = time.time()
            node.set((v, steer))
            print(f'  GO {v:.2f} m/s', flush=True)
            while time.time() - t0 < secs and node.held:
                time.sleep(0.02)
            t1 = time.time()
            completed = int(t1 - t0 >= secs - 0.05)
            node.set((0.0, steer))
            time.sleep(1.0)
            node.set(None)
            log.writerow([args.label, i + 1, f'{v:.3f}', f'{steer:+.5f}', f'{servo:.4f}',
                          f'{t0:.3f}', f'{t1:.3f}', completed])
            fh.flush()
            if completed:
                print(f'  done ({t1 - t0:.1f} s). Release R1.', flush=True)
                i += 1
            else:
                print(f'  R1 released after {t1 - t0:.1f} s -- pass aborted, it will repeat',
                      flush=True)
        print('\nall passes done', flush=True)
    except KeyboardInterrupt:
        print('\n  stopping', flush=True)
    finally:
        node.set((0.0, 0.0))
        time.sleep(0.5)
        node.set(None)
        fh.close()
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
