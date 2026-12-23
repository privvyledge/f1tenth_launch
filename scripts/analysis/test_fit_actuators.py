"""fit_actuators.py transport delay with VESC dropouts cut out, and the chart's configured line.

Needs a sourced ROS 2 environment (the module reads bags with rosbag2_py).
"""
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rosbag2_py')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_driver_transform as cdt  # noqa: E402
import fit_actuators as fa  # noqa: E402

LAG = 0.06


def speeds(ndrop, seed=1):
    """120 s of stepped ERPM; the measurement follows LAG later and reads 0 in each dropout."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, 120, 0.01)
    cmd = 1500 + 1000 * np.sign(np.sin(2 * np.pi * t / 6)) * (1 + 0.2 * np.sin(t))
    meas = np.interp(t - LAG, t, cmd) + rng.normal(0, 20, len(t))
    drops = rng.uniform(5, 115, ndrop)

    def inside(x):
        return np.any([(x >= d) & (x < d + 0.5) for d in drops], axis=0) if ndrop else \
            np.zeros(len(x), bool)
    meas[inside(t)] = 0.0
    return t, cmd, meas, lambda x: ~inside(x)


@pytest.mark.parametrize('ndrop', [0, 3, 10, 30])
def test_delay_survives_dropouts(ndrop):
    t, cmd, meas, keep = speeds(ndrop)
    r = fa.erpm_transport_delay(t, cmd, t, meas, keep)
    assert r['delay_s'] == pytest.approx(LAG, abs=0.0051)      # one 200 Hz step
    assert r['peak_corr'] > 0.5


def test_too_little_data_gives_no_delay_but_still_reports():
    t, cmd, meas, _ = speeds(0)
    r = fa.erpm_transport_delay(t, cmd, t, meas, lambda x: x < 0.5)
    assert np.isnan(r['delay_s']) and r['profile'] == {}
    assert r['core_sample_period_ms'] == pytest.approx(10.0)


def test_chart_draws_the_values_the_fit_was_scored_against(tmp_path, monkeypatch):
    plot = pytest.importorskip('plot_actuators')
    n = 50
    v = np.linspace(0.3, 1.0, n)
    ones = np.ones(n, bool)
    fa.dump_samples(str(tmp_path), 'bag', {'a': -0.87, 's0': 0.55, 'delay_s': 0, 'tau_s': 0},
                    'vslam', v, 0.1 * v, v, np.linspace(0.4, 0.7, n), ones, v, 3800 * v,
                    {'vslam': (v, ones)},
                    {'steer_gain': -1.4, 'steer_offset': 0.56, 'speed_gain': 3750.0})
    labels = []
    monkeypatch.setattr(plot, '_save', lambda fig, out: labels.extend(
        h.get_label() for h in fig.axes[0].get_lines()))
    dump = str(tmp_path / 'bag.samples.npz')
    for chart in ('steer', 'speed'):
        monkeypatch.setattr(sys, 'argv', ['plot', '--chart', chart, '--out', 'x.png', dump])
        plot.main()
    assert 'configured  (gain -1.4, offset 0.56)' in labels
    assert 'configured: 3750 erpm per m/s' in labels


def test_rate_limit_is_compared_in_command_units(monkeypatch):
    """Commands step at 100 Hz: 1 m/s and 0.1 rad at once are beyond 2.5 m/s^2 and 3.2 rad/s,
    0.01 m/s and 0.01 rad are not. Outputs that lag them are transients only in the first case."""
    def classes(dv, dd):
        cmd = [(k * 10_000_000, SimpleNamespace(drive=SimpleNamespace(
            speed=dv * (k >= 1), steering_angle=dd * (k >= 1)))) for k in range(2)]
        erpm = [(10_000_000, SimpleNamespace(data=3940 * dv + 50))]
        servo = [(10_000_000, SimpleNamespace(data=cdt.DEF_STEER_OFFSET - 1.1448 * dd - 0.01))]
        monkeypatch.setattr(cdt, 'read_topics', lambda bag, wanted: {
            t: cmd if t.endswith('ackermann_cmd') else erpm if 'motor' in t else servo
            for t in wanted})
        monkeypatch.setattr(cdt, 'report', got.append)
        monkeypatch.setattr(sys, 'argv', ['check', 'bag', '--join-tol-ms', '1'])
        cdt.main()
        return got[-1]['speed']['counts'], got[-1]['steer']['counts']
    got = []
    assert [c['transient'] for c in classes(1.0, 0.1)] == [1, 1]
    assert [c['mismatch'] for c in classes(0.01, 0.01)] == [1, 1]
