#!/usr/bin/env python3
"""Steering and speed steps while the car is rolling, on the autonomous `drive` channel.

Companion to straight_pass.py, with the same safety chain: nothing moves unless
the operator HOLDS R1, and releasing it hands control back to the joystick.

The run is a list of short cycles. Cycles follow each other for as long as R1 is
held. Release R1 whenever space runs out, drive back with the joystick, hold R1
again: the interrupted cycle is repeated, finished ones are not.

* ``ladder``  each cycle is a straight run-up, then one steering step. For every
  curvature: --repeat steps left, then --repeat steps right.
* ``speed``   each cycle is low, high, low speed at one fixed steering angle, so
  it holds one step up and one step down. The default angle keeps the car on a
  1.178 m circle.
* ``square``  steering about a base curvature while driving the circle. One cycle
  per amplitude: a run-in at the base, then --cycles periods. ``--shape square``
  alternates base + a and base - a every half period (backlash: compare the
  realized up - down difference with 2a). ``--shape steps`` goes base + a, base,
  base - a, base, holding each level --hold s (small-signal lag and dead time).
  --side picks the turn direction; run it once per side.
* ``steer``   steering steps with the wheels OFF THE GROUND (requires --wheels-up):
  a list of angles, each held --hold s, at --speed (0 allowed, |speed| <= 1.0).
  Servo 0.90 is -0.297 rad and 0.22 is +0.297 rad at the configured gain.

Every finished or interrupted segment is appended to --log (wall-clock times).

Usage:
    python3 command_steps.py ladder --log $R/ladder.csv
    python3 command_steps.py speed  --log $R/speed_steps.csv
    python3 command_steps.py square --side L --log $R/square.csv
    python3 command_steps.py square --side L --shape steps --amplitudes 0.05,0.10 \
        --cycles 5 --log $R/lagsteps.csv
    python3 command_steps.py steer --wheels-up --angles 0,-0.297,0,0.297,0 --repeat 2 \
        --log $R/box_steps.csv
    python3 command_steps.py ladder --print-only        # show the plan, no ROS
"""

import argparse
import csv
import math
import os
import signal
import sys
import threading
import time

WHEELBASE = 0.256     # m
MAX_STEER = 0.314     # rad, the symmetric limit the controllers use
MAX_SPEED = 0.8       # m/s
MAX_SPEED_WHEELS_UP = 1.0   # m/s, either direction, wheels off the ground only
JOY_STALE = 0.5       # s without a joystick message counts as R1 released


def ladder_cycles(curvatures, speed, straight, hold, repeat):
    out = []
    for k in curvatures:
        steer = math.atan(WHEELBASE * k)
        for side, sign in (('L', 1.0), ('R', -1.0)):
            out += [(f'k{k:g}{side}', [(speed, 0.0, straight), (speed, sign * steer, hold)])
                    for _ in range(repeat)]
    return out


def speed_cycles(low, high, hold, steer, repeat):
    return [(f'v{low:g}-{high:g}', [(low, steer, hold), (high, steer, hold), (low, steer, hold)])
            for _ in range(repeat)]


def square_cycles(base, amplitudes, speed, sign, shape, period, hold, cycles, runin):
    """One cycle per amplitude: a run-in at the base curvature, then the pattern."""
    def seg(k, secs):
        return (speed, sign * math.atan(WHEELBASE * k), secs)
    out = []
    for a in amplitudes:
        if shape == 'square':
            pattern = [seg(base + a, period / 2), seg(base - a, period / 2)]
        else:
            pattern = [seg(base + a, hold), seg(base, hold), seg(base - a, hold), seg(base, hold)]
        side = 'L' if sign > 0 else 'R'
        out.append((f'{shape}{side}_a{a:g}', [seg(base, runin)] + pattern * cycles))
    return out


def steer_cycles(angles, speed, hold, repeat):
    return [('steer', [(speed, d, hold) for d in angles]) for _ in range(repeat)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['ladder', 'speed', 'square', 'steer'])
    ap.add_argument('--ns', default='/gosling1')
    ap.add_argument('--curvatures', default='0.5,1.0,1.2', help='ladder: 1/m, comma-separated')
    ap.add_argument('--speed', type=float,
                    help='ladder/square: m/s (default 0.4); steer: m/s (default 0)')
    ap.add_argument('--straight', type=float, default=1.5, help='ladder: run-up, s')
    ap.add_argument('--low', type=float, default=0.3, help='speed: m/s')
    ap.add_argument('--high', type=float, default=0.5, help='speed: m/s')
    ap.add_argument('--steer', type=float, default=0.214, help='speed: rad, + = left')
    ap.add_argument('--hold', type=float, default=2.0, help='seconds per step')
    ap.add_argument('--repeat', type=int, default=5, help='ladder/speed/steer: repeats')
    ap.add_argument('--base-curvature', type=float, default=0.85,
                    help='square: 1/m, the route circle (R 1.178 m)')
    ap.add_argument('--amplitudes', default='0.02,0.04,0.08', help='square: 1/m, comma-separated')
    ap.add_argument('--shape', choices=['square', 'steps'], default='square')
    ap.add_argument('--period', type=float, default=1.5, help='square: s per square-wave period')
    ap.add_argument('--cycles', type=int, default=10, help='square: periods per amplitude')
    ap.add_argument('--runin', type=float, default=3.0, help='square: s at the base first')
    ap.add_argument('--side', choices=['L', 'R'], help='square: turn direction (required)')
    ap.add_argument('--angles', default='0,-0.297,0,0.297,0',
                    help='steer: rad, + = left, comma-separated')
    ap.add_argument('--wheels-up', action='store_true',
                    help='steer: confirms the driven wheels are off the ground')
    ap.add_argument('--deadman-button', type=int, default=10, help='R1 on the DualSense (SDL)')
    ap.add_argument('--arm-hold', type=float, default=1.0)
    ap.add_argument('--rate', type=float, default=40.0)
    ap.add_argument('--log')
    ap.add_argument('--print-only', action='store_true')
    args = ap.parse_args()

    if args.speed is None:
        args.speed = 0.0 if args.mode == 'steer' else 0.4
    if args.mode == 'ladder':
        cycles = ladder_cycles([float(c) for c in args.curvatures.split(',')],
                               args.speed, args.straight, args.hold, args.repeat)
    elif args.mode == 'speed':
        cycles = speed_cycles(args.low, args.high, args.hold, args.steer, args.repeat)
    elif args.mode == 'square':
        if not args.side:
            ap.error('square needs --side L or R')
        cycles = square_cycles(args.base_curvature, [float(a) for a in args.amplitudes.split(',')],
                               args.speed, 1.0 if args.side == 'L' else -1.0, args.shape,
                               args.period, args.hold, args.cycles, args.runin)
    else:
        if not args.wheels_up:
            ap.error('steer runs only with the wheels off the ground: pass --wheels-up')
        cycles = steer_cycles([float(d) for d in args.angles.split(',')], args.speed,
                              args.hold, args.repeat)
    for _, segs in cycles:
        for v, steer, secs in segs:
            speed_ok = (abs(v) <= MAX_SPEED_WHEELS_UP if args.mode == 'steer'
                        else 0 < v <= MAX_SPEED)
            if not (speed_ok and abs(steer) <= MAX_STEER and 0 < secs <= 30):
                sys.exit(f'refused: {v} m/s, {steer:+.3f} rad, {secs} s is outside the limits')
    moving = sum(s[2] for _, segs in cycles for s in segs)
    path = sum(abs(s[0]) * s[2] for _, segs in cycles for s in segs)
    print(f'{len(cycles)} cycles, {moving:.0f} s moving, {path:.0f} m of driving', flush=True)
    if args.print_only:
        for name, segs in cycles:
            print(f'  {name:10s} ' + '  '.join(f'{v:.2f} m/s {d:+.3f} rad {s:.1f} s'
                                               for v, d, s in segs))
        return
    if not args.log:
        ap.error('--log is required')

    import rclpy
    import rclpy.executors
    from rclpy.signals import SignalHandlerOptions
    from straight_pass import Driver, wait

    def to_interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, to_interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    ns = args.ns.rstrip('/')
    node = Driver(f'{ns}/drive', f'{ns}/joy', args.deadman_button, args.rate)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    def held():
        return node.held and time.time() - node.last_joy < JOY_STALE

    new = not os.path.exists(args.log) or os.path.getsize(args.log) == 0
    fh = open(args.log, 'a', newline='')
    log = csv.writer(fh)
    if new:
        log.writerow(['mode', 'cycle', 'name', 'segment', 'speed', 'steer_rad',
                      't_start', 't_end', 'completed'])
    try:
        i = 0
        while i < len(cycles):
            print(f'\ncycle {i + 1}/{len(cycles)} ({cycles[i][0]}): line up, then HOLD R1',
                  flush=True)
            wait(node, lambda: not held())
            armed = False
            while not armed:
                wait(node, held)
                t_arm = time.time()
                while held() and time.time() - t_arm < args.arm_hold:
                    time.sleep(0.01)
                armed = held()
            while i < len(cycles) and held():
                name, segs = cycles[i]
                print(f'  {i + 1}/{len(cycles)} {name}', flush=True)
                done = True
                for j, (v, steer, secs) in enumerate(segs):
                    t0 = time.time()
                    node.set((v, steer))
                    while held() and time.time() - t0 < secs:
                        time.sleep(0.005)
                    t1 = time.time()
                    done = t1 - t0 >= secs
                    log.writerow([args.mode, i + 1, name, j, f'{v:.3f}', f'{steer:+.5f}',
                                  f'{t0:.3f}', f'{t1:.3f}', int(done)])
                    if not done:
                        break
                fh.flush()
                if done:
                    i += 1
            node.set((0.0, 0.0))
            time.sleep(1.0)
            node.set(None)
            if i < len(cycles):
                print('  R1 released: reposition; the unfinished cycle repeats', flush=True)
        print('\nall cycles done. Release R1.', flush=True)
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
