"""speed_step_lag.py: the overshoot window is a time, whatever rate sensors/core is polled at."""
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import speed_step_lag as lag  # noqa: E402


@pytest.mark.parametrize('hz', [50, 100])
def test_overshoot_peak_is_found_at_either_rate(hz, capsys):
    """2000 ERPM reached at 0.2 s, then a 30 % peak 0.75 s after that; a later one is ignored."""
    t = np.arange(0.0, 8.0, 1.0 / hz)
    s = t - 1.0
    erpm = 2000 * np.clip(s / 0.2, 0, 1)
    erpm = erpm + 600 * np.exp(-((s - 0.95) / 0.12) ** 2) + 1000 * np.exp(-((s - 2.2) / 0.12) ** 2)
    disp = np.cumsum(erpm) / hz / 60.0 * 6.0
    cmd_t = np.arange(1.0, 7.5, 0.02)
    d = {'core': np.column_stack([t, erpm, disp]),
         'cmd_erpm': np.column_stack([cmd_t, np.full(len(cmd_t), 2000.0)])}
    lag.step_report('bag', d, SimpleNamespace(cpr=6.0, min_erpm=1200.0))
    row = capsys.readouterr().out.splitlines()[-1].split()
    assert float(row[4]) == pytest.approx(30, abs=2)
