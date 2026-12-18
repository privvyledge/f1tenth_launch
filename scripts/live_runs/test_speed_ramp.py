import subprocess
import sys
from pathlib import Path

import pytest

from speed_ramp import ramp_speed


SCRIPT = Path(__file__).with_name('speed_ramp.py')


@pytest.mark.parametrize(('t', 'expected'), [
    (0.0, 0.0), (2.0, 0.2), (4.0, 0.4), (6.0, 0.2), (8.0, 0.0), (9.0, 0.0),
])
def test_profile(t, expected):
    assert ramp_speed(t, 0.4, 4.0) == pytest.approx(expected)


def test_reverse():
    for t in range(1, 8):
        speed = ramp_speed(t, -0.4, 4.0)
        assert speed < 0
        assert speed == -ramp_speed(t, 0.4, 4.0)


def test_monotone():
    up = [ramp_speed(t / 10, 0.4, 4.0) for t in range(41)]
    down = [ramp_speed(t / 10, 0.4, 4.0) for t in range(40, 81)]
    assert all(a < b for a, b in zip(up, up[1:]))
    assert all(a > b for a, b in zip(down, down[1:]))


def test_peak_refused(tmp_path):
    log = tmp_path / 'ramps.csv'
    result = subprocess.run(
        [sys.executable, '-I', '-S', str(SCRIPT), '--peak', '1.01', '--log', str(log)],
        capture_output=True, text=True,
    )
    assert result.returncode == 2
    assert '--peak must be in (0, 1.0] m/s' in result.stderr
    assert not log.exists()


def test_print_only_without_ros(tmp_path):
    log = tmp_path / 'ramps.csv'
    result = subprocess.run(
        [sys.executable, '-I', '-S', str(SCRIPT), '--print-only', '--log', str(log)],
        capture_output=True, text=True, check=True,
    )
    summary, header, *rows = result.stdout.splitlines()
    assert '6 ramps (3 forward, 3 reverse) on /gosling1/drive' in summary
    assert 'forward (m/s)' in header and 'reverse (m/s)' in header
    assert [int(row.split()[0]) for row in rows] == list(range(21))
    assert rows[0].split() == ['0', '0.000', '0.000']
    assert rows[10].split() == ['10', '0.400', '-0.400']
    assert rows[20].split() == ['20', '0.000', '0.000']
    assert not log.exists()
