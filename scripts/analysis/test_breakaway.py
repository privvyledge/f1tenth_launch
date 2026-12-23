"""breakaway.py on synthetic tachometer and command streams with known events."""
import csv
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import breakaway  # noqa: E402

CPM = 395.2
GAIN = 3940.0
POLL = 0.01     # sensors/core at 100 Hz
CMD_DT = 0.025  # drive at 40 Hz


def ramp_cmd(t, t0, ramp_s, peak):
    """speed_ramp.py's triangle, in ERPM."""
    x = np.clip(t - t0, 0, 2 * ramp_s)
    return np.where((t > t0) & (t < t0 + 2 * ramp_s),
                    peak * np.minimum(x, 2 * ramp_s - x) / ramp_s, 0.0) * GAIN


def car(t, cmd_at, brk, drop, floor):
    """A car that starts when |command| reaches brk m/s, then runs at
    max(|command|, floor) until |command| falls below drop. Returns counts."""
    v = np.zeros_like(t)
    moving = False
    for i, ti in enumerate(t):
        c = abs(cmd_at(ti)) / GAIN
        if not moving and c >= brk:
            moving = True
        elif moving and c < drop:
            moving = False
        v[i] = max(c, floor) * np.sign(cmd_at(ti)) if moving else 0.0
    return np.floor(np.cumsum(v) * POLL * CPM)


@pytest.mark.parametrize('peak', [0.4, -0.4])
def test_ramp_start_and_drop(peak):
    t0, ramp_s = 5.0, 10.0
    t = np.arange(0.0, 30.0, POLL)
    t_cmd = np.arange(0.0, 30.0, CMD_DT)
    cmd = ramp_cmd(t_cmd, t0, ramp_s, peak)
    disp = car(t, lambda x: breakaway.held(t_cmd, cmd, x), brk=0.10, drop=0.06, floor=0.0)
    e = breakaway.ramp_events(t, disp, t_cmd, cmd, t0, ramp_s, np.sign(peak))
    # 0.10 m/s = 394 ERPM; the first count needs 1/(0.1*395.2) s more, i.e. ~4 ERPM later
    assert abs(e['start'][1]) == pytest.approx(394, abs=12)
    assert e['cont'] == e['start'] and e['n_motions'] == 1
    assert abs(e['drop'][1]) == pytest.approx(0.06 * GAIN, abs=15)
    # the command keeps rising 0.04 m/s per s, so the 0.5 s after start averages ~0.11 m/s
    assert e['v_after'] == pytest.approx(0.11 * CPM, rel=0.05)


def test_jump_to_speed_floor_shows_in_v_after():
    t0, ramp_s = 2.0, 10.0
    t = np.arange(0.0, 25.0, POLL)
    t_cmd = np.arange(0.0, 25.0, CMD_DT)
    cmd = ramp_cmd(t_cmd, t0, ramp_s, 0.4)
    disp = car(t, lambda x: breakaway.held(t_cmd, cmd, x), brk=0.05, drop=0.05, floor=0.22)
    e = breakaway.ramp_events(t, disp, t_cmd, cmd, t0, ramp_s, 1.0)
    assert e['start'][1] / GAIN == pytest.approx(0.05, abs=0.005)
    assert e['v_after'] / CPM == pytest.approx(0.22, rel=0.05)


def test_move_stop_move_splits_start_and_cont():
    t0, ramp_s = 1.0, 10.0
    t = np.arange(0.0, 25.0, POLL)
    t_cmd = np.arange(0.0, 25.0, CMD_DT)
    cmd = ramp_cmd(t_cmd, t0, ramp_s, 0.4)
    disp = car(t, lambda x: breakaway.held(t_cmd, cmd, x), brk=0.08, drop=0.0, floor=0.0)
    # a 2 s stall at t = 4..6 s, while commanded ~0.12-0.20 m/s
    stall = (t >= 4.0) & (t < 6.0)
    hold = disp[np.argmax(stall)]
    after = t >= 6.0
    disp = np.where(stall, hold, disp)
    disp[after] = disp[after] - (disp[np.argmax(after)] - hold)
    e = breakaway.ramp_events(t, disp, t_cmd, cmd, t0, ramp_s, 1.0)
    assert e['n_motions'] == 2
    assert e['start'][0] < 4.0 < 6.0 <= e['cont'][0]
    assert e['cont'][1] == pytest.approx(0.04 * 5.0 * GAIN, abs=15)


def test_jitter_below_min_counts_is_not_a_start():
    t = np.arange(0.0, 25.0, POLL)
    t_cmd = np.arange(0.0, 25.0, CMD_DT)
    cmd = ramp_cmd(t_cmd, 1.0, 10.0, 0.4)
    disp = np.zeros_like(t)
    disp[(t > 2.0) & (t < 2.5)] = 1.0   # one hall flicker forward, then back
    disp[(t > 3.0)] = 2.0               # two counts and nothing more
    e = breakaway.ramp_events(t, disp, t_cmd, cmd, 1.0, 10.0, 1.0)
    assert e['start'] is None and e['drop'] is None and e['n_motions'] == 0


def test_pass_delay_stop_and_overshoot():
    t = np.arange(0.0, 20.0, POLL)
    t_cmd = np.arange(0.0, 20.0, CMD_DT)
    cmd = np.where((t_cmd >= 5.0) & (t_cmd < 10.0), 0.12 * GAIN, 0.0)
    v = np.zeros_like(t)
    v[(t >= 5.30) & (t < 5.8)] = 0.30   # starts 0.3 s late, overshoots
    v[(t >= 5.8) & (t < 8.0)] = 0.12    # then stops at 8 s, still commanded
    disp = np.floor(np.cumsum(v) * POLL * CPM)
    e = breakaway.pass_events(t, disp, t_cmd, cmd, 5.0, 10.0)
    assert e['cmd'] == pytest.approx(0.12 * GAIN)
    assert e['delay'] == pytest.approx(0.30, abs=0.02)
    assert e['stopped_after'] == pytest.approx(3.0, abs=0.02)
    assert e['v_steady'] is None
    assert e['v_peak'] / CPM == pytest.approx(0.30, rel=0.05)


def test_pass_that_never_moves():
    t = np.arange(0.0, 20.0, POLL)
    t_cmd = np.arange(0.0, 20.0, CMD_DT)
    cmd = np.where((t_cmd >= 5.0) & (t_cmd < 10.0), 0.04 * GAIN, 0.0)
    e = breakaway.pass_events(t, np.zeros_like(t), t_cmd, cmd, 5.0, 10.0)
    assert e['delay'] is None and e['counts'] == 0


def test_main_end_to_end(tmp_path, monkeypatch, capsys):
    t = np.arange(0.0, 60.0, POLL)
    t_cmd = np.arange(0.0, 60.0, CMD_DT)
    cmd = ramp_cmd(t_cmd, 5.0, 10.0, 0.4) + ramp_cmd(t_cmd, 30.0, 10.0, -0.4)
    disp = car(t, lambda x: breakaway.held(t_cmd, cmd, x), brk=0.10, drop=0.06, floor=0.0)
    data = {'core': np.column_stack([t, disp, np.zeros_like(t)]),
            'cmd': np.column_stack([t_cmd, cmd])}
    monkeypatch.setattr(breakaway, 'read_bag', lambda *_: data)
    log = tmp_path / 'ramps.csv'
    with open(log, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['label', 'ramp', 'direction', 'peak', 'ramp_s', 'steer_rad',
                    't_start', 't_end', 'completed'])
        w.writerow(['ramp', 1, 'fwd', '0.400', '10.000', '+0.00000', '5.0', '25.0', 1])
        w.writerow(['ramp', 2, 'rev', '0.400', '10.000', '+0.00000', '30.0', '50.0', 1])
    monkeypatch.setattr(sys, 'argv', ['breakaway.py', 'bag', '--ramps', str(log)])
    breakaway.main()
    out = capsys.readouterr().out
    assert 'command slope 158 ERPM/s' in out
    fwd = out.split('forward start:')[1].split()[0]
    rev = out.split('reverse start:')[1].split()[0]
    assert float(fwd) == pytest.approx(394, abs=12)
    assert float(rev) == pytest.approx(-394, abs=12)


def test_ramp_cut_off_by_the_end_of_the_bag_is_left_out(tmp_path, monkeypatch, capsys):
    t = np.arange(0.0, 30.0, POLL)
    tc = np.arange(0.0, 30.0, CMD_DT)
    cmd = ramp_cmd(tc, 5.0, 4.0, 0.4) + ramp_cmd(tc, 25.0, 4.0, 0.4)
    disp = car(t, lambda x: np.interp(x, tc, cmd), 0.2, 0.1, 0.15)
    monkeypatch.setattr(breakaway, 'read_bag', lambda *a: {
        'core': np.column_stack([t, disp]), 'cmd': np.column_stack([tc, cmd])})
    log = tmp_path / 'ramps.csv'
    log.write_text('label,ramp,direction,peak,ramp_s,t_start,t_end,completed\n'
                   'a,1,fwd,0.4,4,5.0,13.0,1\na,2,fwd,0.4,4,25.0,33.0,1\n')
    monkeypatch.setattr(sys, 'argv', ['breakaway.py', 'bag', '--ramps', str(log)])
    breakaway.main()
    out = capsys.readouterr().out
    assert 'Ramps (1 in the bag' in out and '\n       a 1' in out and 'a 2' not in out
