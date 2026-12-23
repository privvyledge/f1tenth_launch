"""score_localizer.py: convergence, truth lookup and covariance checks on known inputs.

Needs a sourced ROS 2 environment (the module reads bags with rosbag2_py).
"""
import math
import os
import sys

import numpy as np
import pytest

pytest.importorskip('rosbag2_py')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_localizer as sl  # noqa: E402

BAR, SETTLE, GAP = 0.126, 2.0, 0.3


def converge(t, e):
    return sl.converge_time(np.asarray(t, float), np.asarray(e, float), t[0], BAR, SETTLE, GAP)


@pytest.mark.parametrize('t', [
    np.arange(300) / 30.0,
    np.arange(300) / 29.97,
    np.sort(np.arange(600) / 60 + np.random.default_rng(0).normal(0, 1e-3, 600)),
], ids=['30 Hz', '29.97 Hz', '60 Hz jittered'])
def test_perfect_tracking_converges_at_once(t):
    assert converge(t, np.zeros(len(t))) == 0.0


def test_convergence_starts_after_the_last_bad_sample():
    t = np.arange(0, 10, 0.02)
    e = np.where((t < 1.0) | (np.abs(t - 2.5) < 0.005), 0.5, 0.01)
    assert converge(t, e) == pytest.approx(2.52, abs=1e-6)


def test_two_samples_two_seconds_apart_prove_nothing():
    assert converge([0.0, 2.0], [0.0, 0.0]) is None


def test_gap_restarts_the_settle_time():
    t = np.concatenate([np.arange(0, 1.5, 0.02), np.arange(2.5, 6, 0.02)])
    assert converge(t, np.zeros(len(t))) == pytest.approx(2.5)


def test_bad_or_missing_end_does_not_converge():
    t = np.arange(0, 2.0 + 1e-9, 0.02)
    e = np.zeros(len(t))
    e[-1] = 0.5                                 # exactly at the settle end
    assert converge(t, e) is None
    assert converge(t[:-5], e[:-5]) is None     # the run stops before it


def line(t, yaw=math.nan):
    return np.array([[ti, 2 * ti, -ti, yaw] for ti in t])


def test_truth_is_interpolated_only_inside_short_gaps():
    truth = line([0.0, 0.1, 10.0, 10.1])
    got = sl.truth_at(truth, np.array([0.05, 0.19, 5.0, 9.95, 10.05]), 0.15)
    np.testing.assert_allclose(got[[0, 4], 0], [0.1, 20.1])
    np.testing.assert_allclose(got[[0, 4], 1], [-0.05, -10.05])
    assert np.isnan(got[1:4]).all()


def test_exact_truth_times_count_even_beside_a_gap():
    truth = line([0.0, 10.0, 20.0])
    np.testing.assert_allclose(sl.truth_at(truth, truth[:, 0], 0.15)[:, 0], [0.0, 20.0, 40.0])


def test_no_truth_before_the_first_or_after_the_last_sample():
    assert np.isnan(sl.truth_at(line([1.0, 1.1]), np.array([0.95, 1.15]), 0.15)).all()


def test_truth_yaw_wraps_on_the_short_arc():
    truth = np.array([[0, 0, 0, math.radians(179)], [0.1, 0, 0, math.radians(-179)]])
    yaw = math.degrees(sl.truth_at(truth, np.array([0.05]), 0.15)[0, 2])
    assert abs(yaw) == pytest.approx(180.0)


def test_covariance_ellipse():
    err = np.array([0.1, 0.0])
    assert sl.inside_2sigma(err, np.diag([0.06, 0.01]) ** 2) is True
    assert sl.inside_2sigma(err, np.diag([0.04, 0.01]) ** 2) is False
    assert sl.inside_2sigma(err, np.array([[0.01, 0.02], [0.02, 0.01]])) is None    # indefinite
    assert sl.inside_2sigma(err, np.diag([0.01, 0.0])) is None                      # singular
    assert sl.inside_2sigma(err, np.array([[math.nan, 0], [0, 1.0]])) is None


def fake_run(monkeypatch, cov):
    """A run that sits 0.1 m from the truth, with one covariance on every fix."""
    t = np.arange(0, 5, 0.02)
    z = np.zeros_like(t)
    mo = np.column_stack([t, z, z, z])
    ob = np.column_stack([t, z + 0.1, z, z])
    cxx, cxy, cyy, caa = cov
    poses = np.column_stack([t, z + 0.1, z, z, z + cxx, z + cxy, z + cyy, z, z, z + caa])
    monkeypatch.setattr(sl, 'collect', lambda *a: (mo, ob, poses, [0.0],
                                                   np.empty((0, 2)), np.empty((0, 2))))
    return np.column_stack([t, z, z, z])


def score(monkeypatch, tmp_path, cov, *extra):
    truth = fake_run(monkeypatch, cov)
    path = tmp_path / 'truth.csv'
    np.savetxt(path, truth, delimiter=',', header='t,x,y,yaw', comments='')
    monkeypatch.setattr(sys, 'argv', ['score_localizer.py', 'bag', '--truth', str(path),
                                      '--pose-topic', 'amcl_pose', *extra])
    sl.main()


def test_invalid_covariance_counts_as_outside(monkeypatch, tmp_path, capsys):
    score(monkeypatch, tmp_path, (0.01, 0.02, 0.01, -1.0))
    out, err = capsys.readouterr()
    rows = {ln[:14].strip(): ln[14:].split('|')[0].split() for ln in out.splitlines() if '|' in ln}
    assert rows['2sig xy %'] == ['0.0'] and rows['2sig yaw %'] == ['0.0']
    assert rows['scored %'] == ['100.0'] and rows['pos mean mm'] == ['100.0']
    assert 'WARNING 250 of 250 fixes' in err


def test_csv_appends_only_to_matching_columns(monkeypatch, tmp_path, capsys):
    good, old = tmp_path / 'runs.csv', tmp_path / 'old.csv'
    for _ in range(2):
        score(monkeypatch, tmp_path, (0.01, 0.0, 0.01, 0.01), '--csv', str(good))
    lines = good.read_text().splitlines()
    assert len(lines) == 3 and lines[1] == lines[2]
    old.write_text('pose_topic,run,n,seeds,pos_mean_mm\n')
    with pytest.raises(SystemExit, match='other columns'):
        score(monkeypatch, tmp_path, (0.01, 0.0, 0.01, 0.01), '--csv', str(old))
    assert old.read_text().count('\n') == 1
