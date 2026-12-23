"""check_map_frame.py --skip leaves the same seconds out of every figure.

Needs a sourced ROS 2 environment (the module reads bags with rosbag2_py).
"""
import os
import sys

import numpy as np
import pytest

pytest.importorskip('rosbag2_py')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_map_frame as cmf  # noqa: E402


def test_skip_applies_to_the_path_figures(monkeypatch, capsys):
    """5 m of motion in the first 10 s, 1 m in the next 10 s; transforms arrive out of order."""
    t = np.arange(0, 20.01, 0.1)
    x = np.where(t < 10, 0.5 * t, 5 + 0.1 * (t - 10))
    z = np.zeros_like(t)
    ob = np.column_stack([t, x, z, z])
    mo = np.column_stack([t, z, z, z])[::-1]
    monkeypatch.setattr(cmf, 'collect', lambda *a: (mo.copy(), ob.copy(), np.empty((0, 7))))

    def path_line(*extra):
        monkeypatch.setattr(sys, 'argv', ['check', 'bag', *extra])
        cmf.main()
        out = capsys.readouterr().out
        return next(ln.split() for ln in out.splitlines() if 'path length' in ln)
    assert path_line()[2:7] == ['6.00', 'm', 'start->end', '6.00', 'm']
    assert path_line('--skip', '10')[2:7] == ['1.00', 'm', 'start->end', '1.00', 'm']
