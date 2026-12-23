"""speed_steps.py on a synthetic drive: a pass taped at 0 m must not crash or skew the gains."""
import csv
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import speed_steps  # noqa: E402

COUNTS_PER_M = 395.0
PASSES = [('stair', 1, 0.0, 10.0, 15.0), ('stair', 2, 0.5, 30.0, 35.0)]  # label, pass, v, t0, t1


def fake_bag(_bag, _ns):
    t = np.arange(0.0, 50.0, 0.02)
    v = np.zeros_like(t)
    for _, _, speed, a, b in PASSES:
        v[(t >= a) & (t < b)] = speed
    x = np.cumsum(v) * 0.02
    disp = np.round(x * COUNTS_PER_M)
    zero = np.zeros_like(t)
    cmd = np.zeros_like(t)
    cmd[(t >= 10) & (t < 15)] = 900.0
    cmd[(t >= 30) & (t < 35)] = 1875.0
    noise = 1e-3 * np.sin(t)  # parked odometry is never exactly still
    return {
        'core': np.column_stack([t, v * COUNTS_PER_M * 10, disp]),
        'cmd_erpm': np.column_stack([t, cmd]),
        'cmd_servo': np.column_stack([t, zero + 0.56]),
        'imu': np.column_stack([t, zero]),
        'vslam': np.column_stack([t, x + noise, zero, zero]),
    }


def run(tmp_path, monkeypatch, tape_rows):
    passes = tmp_path / 'passes.csv'
    with open(passes, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['label', 'pass', 'speed', 'steer_rad', 'servo', 't_start', 't_end', 'completed'])
        for lab, n, v, a, b in PASSES:
            w.writerow([lab, n, v, 0, 0.56, a, b, 1])
    tape = tmp_path / 'tape.csv'
    tape.write_text('\n'.join(tape_rows) + '\n')
    monkeypatch.setattr(speed_steps, 'read_bag', fake_bag)
    monkeypatch.setattr(sys, 'argv', ['speed_steps.py', 'bag', '--passes', str(passes),
                                      '--tape', str(tape)])
    speed_steps.main()


def test_zero_tape_is_reported_and_excluded(tmp_path, monkeypatch, capsys):
    run(tmp_path, monkeypatch, ['stair,1,0', 'stair,2,2.5'])
    out = capsys.readouterr().out
    line = out.split('stair 1:')[1].splitlines()[0]
    assert 'tachometer +0 counts' in line and 'wheels turned' not in line
    tape_gain = float(out.split('vs tape:  median')[1].split()[0])
    assert tape_gain == pytest.approx(COUNTS_PER_M * 10, rel=0.005)
    assert out.count('n=1') == 3  # s0, VSLAM gain and tape gain all come from pass 2 alone


def test_zero_tape_with_turning_wheels_is_flagged(tmp_path, monkeypatch, capsys):
    run(tmp_path, monkeypatch, ['stair,1,0', 'stair,2,0.0'])
    out = capsys.readouterr().out
    assert 'the wheels turned' in out.split('stair 2:')[1].splitlines()[0]
    assert 'the wheels turned' not in out.split('stair 1:')[1].splitlines()[0]


@pytest.mark.parametrize('bad', ['-1.0', 'nan'])
def test_impossible_tape_reading_is_refused(tmp_path, monkeypatch, bad):
    with pytest.raises(SystemExit, match='not a distance'):
        run(tmp_path, monkeypatch, ['stair,1,' + bad])


@pytest.mark.parametrize('gap', [None, (30.95, 31.15), (34.85, 35.05)])
def test_vslam_gap_at_the_window_edge_leaves_the_gain(tmp_path, monkeypatch, capsys, gap):
    def bag(*a):
        d = fake_bag(*a)
        if gap:
            t = d['vslam'][:, 0]
            d['vslam'] = d['vslam'][(t < gap[0]) | (t > gap[1])]
        return d
    passes = tmp_path / 'passes.csv'
    passes.write_text('label,pass,speed,steer_rad,servo,t_start,t_end,completed\n'
                      'stair,2,0.5,0,0.56,30.0,35.0,1\n')
    monkeypatch.setattr(speed_steps, 'read_bag', bag)
    monkeypatch.setattr(sys, 'argv', ['speed_steps.py', 'bag', '--passes', str(passes)])
    speed_steps.main()
    gain = float(capsys.readouterr().out.split('vs VSLAM: median')[1].split()[0])
    assert gain == pytest.approx(COUNTS_PER_M * 10, rel=0.005)
