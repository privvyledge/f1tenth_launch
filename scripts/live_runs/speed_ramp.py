#!/usr/bin/env python3
"""Drive triangular speed ramps on the autonomous `drive` channel.

Line up the car, then hold R1 to start each ramp. Keep holding through the
rise and fall, then release to arm the next ramp. Releasing R1 during a ramp
commands zero and repeats that ramp on the next hold, unless the release comes
on the way down with the command already below --done-below: the car has
stopped by then, so the ramp counts as complete.

Run against an already-running stack with this script as the sole publisher
on ``<ns>/drive``. Each ramp attempt is appended to --log.
"""

import argparse
import csv
import math
import signal
import threading
import time


def ramp_speed(t, peak, ramp):
    """Return the commanded speed at elapsed time t for a signed peak."""
    if t <= 0 or t >= 2 * ramp:
        return 0.0
    return peak * (min(t, 2 * ramp - t) / ramp)


def done_on_release(t, peak, ramp, done_below):
    """True when a release at elapsed time t still leaves a complete ramp:
    past the peak, with the commanded speed magnitude below done_below."""
    return t >= ramp and abs(ramp_speed(t, peak, ramp)) < done_below


def wait(node, cond, warn_every=10.0):
    """Wait for a truthy result from cond, warning if the joystick goes quiet."""
    last_warn = time.monotonic()
    while not (result := cond()):
        time.sleep(0.02)
        now = time.monotonic()
        if now - node.last_joy > 2.0 and now - last_warn > warn_every:
            print('  (no joystick messages for 2 s -- is the controller connected?)', flush=True)
            last_warn = now
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ns', default='/gosling1')
    ap.add_argument('--peak', type=float, default=0.4, help='peak speed magnitude, m/s')
    ap.add_argument('--ramp', type=float, default=10.0, help='seconds from zero to peak')
    ap.add_argument('--forward', type=int, default=3, help='number of forward ramps')
    ap.add_argument('--reverse', type=int, default=3, help='number of reverse ramps')
    ap.add_argument('--steer', type=float, default=0.0, help='steering angle, rad')
    ap.add_argument('--deadman-button', type=int, default=10, help='R1 on the DualSense (SDL)')
    ap.add_argument('--arm-hold', type=float, default=1.0,
                    help='seconds of continuous deadman hold before a ramp starts')
    ap.add_argument('--rate', type=float, default=40.0, help='drive publish rate, Hz')
    ap.add_argument('--done-below', type=float, default=0.03,
                    help='a release on the way down below this command (m/s) completes the ramp; '
                         'keep it under the measured drop speed (0.042-0.045 m/s on 2026-12-19)')
    ap.add_argument('--log', required=True)
    ap.add_argument('--label', default='ramp')
    ap.add_argument('--print-only', action='store_true', help='print the plan and speed profile')
    args = ap.parse_args()

    if not 0 < args.peak <= 1.0:
        ap.error('--peak must be in (0, 1.0] m/s')
    secs = 2 * args.ramp
    if not math.isfinite(secs) or secs <= 0:
        ap.error('--ramp must be positive and finite with a finite total duration')
    if min(args.forward, args.reverse) < 0:
        ap.error('--forward and --reverse must be nonnegative')
    if not math.isfinite(args.steer):
        ap.error('--steer must be finite')
    if args.deadman_button < 0:
        ap.error('--deadman-button must be nonnegative')
    if not math.isfinite(args.arm_hold) or args.arm_hold < 0:
        ap.error('--arm-hold must be nonnegative and finite')
    if not math.isfinite(args.rate) or args.rate <= 0:
        ap.error('--rate must be positive and finite')
    if not math.isfinite(args.done_below) or args.done_below < 0:
        ap.error('--done-below must be nonnegative and finite')

    ns = args.ns.rstrip('/')
    plan = [('fwd', 'forward', args.peak)] * args.forward
    plan += [('rev', 'reverse', -args.peak)] * args.reverse
    print(f'{len(plan)} ramps ({args.forward} forward, {args.reverse} reverse) on {ns}/drive, '
          f'{args.peak:.2f} m/s peak, {args.ramp:.1f} s up + {args.ramp:.1f} s down, '
          f'steering {args.steer:+.5f} rad, deadman = button {args.deadman_button} on {ns}/joy',
          flush=True)
    if args.print_only:
        if plan:
            profiles = {name: peak for _, name, peak in plan}
            print(f'{"t (s)":>6}' + ''.join(f'{name + " (m/s)":>16}' for name in profiles))
            for step in range(math.ceil(secs) + 1):
                t = min(step, secs)
                print(f'{t:6g}' + ''.join(f'{ramp_speed(t, peak, args.ramp):16.3f}'
                                        for peak in profiles.values()))
        return

    import rclpy
    import rclpy.executors
    from ackermann_msgs.msg import AckermannDriveStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy

    class Driver(Node):
        def __init__(self, drive_topic, joy_topic, button, rate):
            super().__init__('speed_ramp')
            self._pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
            self.create_subscription(Joy, joy_topic, self._on_joy, qos_profile_sensor_data)
            self._button = button
            self._lock = threading.Lock()
            self._cmd = None          # (speed, steer), or None = publish nothing
            self.held_since = None
            self.last_joy = 0.0
            self.create_timer(1.0 / rate, self._tick)

        def _on_joy(self, msg):
            self.last_joy = time.monotonic()
            held = len(msg.buttons) > self._button and msg.buttons[self._button] == 1
            if not held:
                self.held_since = None
            elif self.held_since is None:
                self.held_since = self.last_joy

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

    def armed_since():
        held_since = node.held_since
        if held_since is not None and time.monotonic() - held_since >= args.arm_hold:
            return held_since

    # SIGTERM must still command zero on the way out.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    with open(args.log, 'a', newline='') as fh:
        log = csv.writer(fh)
        if fh.tell() == 0:
            log.writerow(['label', 'ramp', 'direction', 'peak', 'ramp_s', 'steer_rad',
                          't_start', 't_end', 'completed'])
            fh.flush()

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = Driver(f'{ns}/drive', f'{ns}/joy', args.deadman_button, args.rate)
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()

        try:
            i = 0
            while i < len(plan):
                direction, name, peak = plan[i]
                print(f'\nramp {i + 1}/{len(plan)}: {name} to {args.peak:.2f} m/s '
                      f'over {args.ramp:.1f} s up + {args.ramp:.1f} s down -- '
                      f'line up, then HOLD R1', flush=True)
                wait(node, lambda: node.held_since is None)
                held_since = wait(node, armed_since)
                t0 = time.time()
                start = time.monotonic()
                completed = 0
                node.set((0.0, args.steer))
                print('  GO', flush=True)
                while node.held_since == held_since:
                    elapsed = time.monotonic() - start
                    if elapsed >= secs:
                        completed = 1
                        break
                    node.set((ramp_speed(elapsed, peak, args.ramp), args.steer))
                    time.sleep(min(0.02, secs - elapsed))
                node.set((0.0, args.steer))
                t1 = time.time()
                elapsed = time.monotonic() - start
                if not completed and done_on_release(elapsed, peak, args.ramp, args.done_below):
                    completed = 1
                time.sleep(1.0)
                node.set(None)
                log.writerow([args.label, i + 1, direction, f'{args.peak:.3f}', f'{args.ramp:.3f}',
                              f'{args.steer:+.5f}', f'{t0:.3f}', f'{t1:.3f}', completed])
                fh.flush()
                if completed:
                    print(f'  done ({elapsed:.1f} s). Release R1.', flush=True)
                    i += 1
                else:
                    print(f'  R1 released after {elapsed:.1f} s -- ramp aborted, it will repeat',
                          flush=True)
            print('\nall ramps done', flush=True)
        except KeyboardInterrupt:
            print('\n  stopping', flush=True)
        finally:
            node.set((0.0, 0.0))
            time.sleep(1.0)
            node.set(None)
            executor.shutdown()
            spinner.join(timeout=2.0)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
