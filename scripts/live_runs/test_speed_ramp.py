import subprocess
import sys
from pathlib import Path

import pytest

from speed_ramp import done_on_release, ramp_speed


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


@pytest.mark.parametrize(('t', 'expected'), [
    (19.97, True),    # the 2026-12-19 release: car long stopped
    (19.3, True),     # command 0.028 m/s, under the 0.03 default
    (19.2, False),    # command 0.032 m/s, the car may still be rolling
    (10.0, False),    # at the peak
    (0.3, False),     # command 0.012 m/s but on the way up
])
def test_done_on_release(t, expected):
    assert done_on_release(t, 0.4, 10.0, 0.03) is expected


def test_done_on_release_reverse():
    assert done_on_release(19.5, -0.4, 10.0, 0.03)
    assert not done_on_release(15.0, -0.4, 10.0, 0.03)


def test_done_below_refused(tmp_path):
    log = tmp_path / 'ramps.csv'
    result = subprocess.run(
        [sys.executable, '-I', '-S', str(SCRIPT), '--done-below', '-0.1', '--log', str(log)],
        capture_output=True, text=True,
    )
    assert result.returncode == 2
    assert '--done-below must be nonnegative and finite' in result.stderr
