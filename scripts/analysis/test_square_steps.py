"""square_steps.py on a simulated car with known dead time, lag and steering play.

The schedule is command_steps.py's own, so a change there that breaks the log
the analysis reads shows up here.
"""
import csv
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'live_runs'))
import square_steps  # noqa: E402
from command_steps import WHEELBASE, square_cycles  # noqa: E402

L = WHEELBASE
CPM = 395.2
SPEED = 0.4
BASE = 0.85
T_WALL = 1.8e9          # an epoch-sized clock, as on the robot
D0, JITTER = 0.06, 0.02  # dead time: fixed part plus the 50 Hz PWM wait


def simulate(tmp_path, play=0.0, tau=0.08, noise=0.01, bias=0.004, seed=1):
    """Bag-shaped arrays plus a command_steps-format log for both shapes, both sides."""
    rng = np.random.default_rng(seed)
    sched = []
    for side, sign in (('L', 1.0), ('R', -1.0)):
        sched += square_cycles(BASE, [0.02, 0.04, 0.08], SPEED, sign, 'square', 1.5, 2.0, 10, 3.0)
        sched += square_cycles(BASE, [0.05, 0.10], SPEED, sign, 'steps', 1.5, 2.0, 5, 3.0)

    # Timeline: 20 s still, 2 s straight, then the cycles back to back, 2 s still at the end.
    log_rows, changes = [], [(T_WALL, 0.0, 0.0), (T_WALL + 20.0, SPEED, 0.0)]
    t = T_WALL + 22.0
    for i, (name, segs) in enumerate(sched):
        for j, (v, steer, secs) in enumerate(segs):
            log_rows.append(['square', i + 1, name, j, f'{v:.3f}', f'{steer:+.5f}',
                             f'{t:.3f}', f'{t + secs:.3f}', 1])
            changes.append((t, v, steer))
            t += secs
    changes.append((t, 0.0, 0.0))
    t_end = t + 2.0

    # drive at 40 Hz: a change goes out on the next tick after the script sets it.
    t_drive = np.arange(T_WALL, t_end, 0.025)
    ct = np.array([c[0] for c in changes])
    idx = np.searchsorted(ct, t_drive, side='right') - 1
    d_speed = np.array([changes[i][1] for i in idx])
    d_steer = np.array([changes[i][2] for i in idx])
    t_servo = t_drive + 0.002

    # Actuator at 1 kHz: each command change takes effect after its own dead time,
    # then a first-order servo, then the linkage play, then the kinematic yaw rate.
    dt = 0.001
    ts = np.arange(T_WALL, t_end, dt)
    eff_t, eff_v = [T_WALL], [0.0]
    for k in range(1, len(d_steer)):
        if d_steer[k] != d_steer[k - 1]:
            eff_t.append(t_servo[k] + D0 + rng.uniform(0, JITTER))
            eff_v.append(d_steer[k])
    target = np.array(eff_v)[np.searchsorted(np.array(eff_t), ts, side='right') - 1]
    servo = np.empty_like(ts)
    wheel = np.empty_like(ts)
    s = w = 0.0
    a = dt / tau
    for k in range(len(ts)):
        s += a * (target[k] - s)
        if s > w + play / 2:
            w = s - play / 2
        elif s < w - play / 2:
            w = s + play / 2
        servo[k], wheel[k] = s, w
    v = np.array([changes[i][1] for i in np.searchsorted(ct, ts, side='right') - 1])
    v = np.convolve(v, np.ones(100) / 100)[:len(v)]   # the speed loop is not instant (causal)
    yaw = v * np.tan(wheel) / L
    x = np.cumsum(v) * dt

    t_imu = np.arange(T_WALL, t_end, 0.01)
    imu_raw = -(np.interp(t_imu, ts, yaw) + bias) + rng.normal(0, noise, len(t_imu))
    disp = np.floor(np.interp(t_imu, ts, x) * CPM)
    data = {
        'imu': np.column_stack([t_imu, imu_raw]),
        'core': np.column_stack([t_imu, disp, disp * 0]),
        'drive': np.column_stack([t_drive, d_steer, d_speed]),
        'servo': np.column_stack([t_servo, -1.1448 * d_steer + 0.56]),
    }
    path = tmp_path / 'square.csv'
    with open(path, 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(['mode', 'cycle', 'name', 'segment', 'speed', 'steer_rad',
                     't_start', 't_end', 'completed'])
        wr.writerows(log_rows)
    return data, square_steps.read_logs([str(path)])


def args():
    return SimpleNamespace(counts_per_m=CPM, wheelbase=L, gyro_bias=None, runin_window=1.0,
                           square_window=0.3, steps_window=0.8)


def w_expected(play):
    """Play in steering angle -> width in curvature at the base."""
    d = math.atan(L * BASE)
    return (math.tan(d + play / 2) - math.tan(d - play / 2)) / L


@pytest.mark.parametrize('noise', [0.0, 0.01])
def test_no_play(tmp_path, noise):
    data, segs = simulate(tmp_path, play=0.0, noise=noise)
    rep, _, _ = square_steps.analyse(data, segs, args())
    assert abs(rep['gyro_bias'] - 0.004) < 1e-3
    for side in 'LR':
        assert abs(rep['operating_point'][side]['gain_mean'] - 1.0) < 0.02
        fit = rep['square'][side]['backlash_fit']
        assert fit['w'] < 0.01 and abs(fit['g'] - 1.0) < 0.05
    expect_d = D0 + JITTER / 2 + 0.002
    tol = 0.006 if noise == 0 else 0.02
    for key, g in rep['lag'].items():
        if 'a0.02' in key and noise:
            continue     # 0.005 rad steps under driven gyro noise: reported, not asserted
        assert abs(g['ensemble']['d'] - expect_d) < tol, key
        assert abs(g['ensemble']['tau'] - 0.08) < (0.01 if noise == 0 else 0.03), key
        assert abs(g['d_q25_50_75'][1] - expect_d) < tol + 0.01, key
    assert rep['limiter']['with_intermediate_servo'] == 0
    assert rep['limiter']['drive_stamp_found'] == rep['limiter']['transitions']


@pytest.mark.parametrize('noise', [0.0, 0.01])
def test_play(tmp_path, noise):
    play = 0.01   # rad of total play at the wheel
    want = w_expected(play)
    data, segs = simulate(tmp_path, play=play, noise=noise)
    rep, _, _ = square_steps.analyse(data, segs, args())
    tol = 0.003 if noise == 0 else 0.008
    for side in 'LR':
        assert abs(rep['square'][side]['backlash_fit']['w'] - want) < tol, side
        for amp in (0.05, 0.1):
            h = rep['steps_hysteresis'][f'{side}_a{amp:g}']
            assert abs(h['w_mean'] - want) < tol, (side, amp, h)
    # Reversals cross the play first: their response starts later than same-direction steps.
    for side in 'LR':
        rev = rep['lag'][f'steps_{side}_a0.1_rev']['ensemble']
        same = rep['lag'][f'steps_{side}_a0.1_same']['ensemble']
        assert rev['d'] + rev['tau'] > same['d'] + same['tau']


def test_interrupted_cycle_is_skipped(tmp_path):
    """An R1 release mid-cycle: the cut segment and what follows it are not paired."""
    data, segs = simulate(tmp_path, noise=0.0)
    cut = next(i for i, s in enumerate(segs) if s['name'] == 'squareL_a0.04' and s['seg'] == 5)
    segs[cut]['done'] = False
    segs[cut]['t1'] = segs[cut]['t0'] + 0.2
    # command_steps logs nothing more for that cycle; it repeats later from segment 0.
    segs = [s for s in segs if not (s['name'] == 'squareL_a0.04' and s['seg'] > 5)]
    rep, _, trans = square_steps.analyse(data, segs, args())
    assert not any(x['a'] == 0.04 and x['side'] == 'L' and x['seg'] >= 5 for x in trans)
    assert rep['square']['L']['per_amplitude'][0.04]['n'] < rep['square']['L']['per_amplitude'][0.02]['n']
