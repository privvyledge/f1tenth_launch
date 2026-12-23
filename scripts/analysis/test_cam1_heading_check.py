"""cam1_heading_check.py reads both CSVs still_stop_fits.py writes."""
import csv
import math
import os
import re
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cam1_heading_check as chc  # noqa: E402

LEGACY = ['stop', 't_start', 't_end', 'n_scans', 'x', 'y', 'yaw_deg', 'score', 'valid', 'sticker']
PROTOCOL = ['drive', 'line', 'sticker', 'role', 'status', 'window_start', 'window_end',
            'x', 'y', 'yaw_deg', 'score', 'gated', 'reason']
# still 10 s at x = 0, 2, 4 and 6 m on a line along +x, with 10 s of driving between stops
STOPS = [(20.0 * i, 20.0 * i + 10.0, 2.0 * i) for i in range(4)]


def write(path, cols, rows):
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, restval='')
        w.writeheader()
        w.writerows(rows)


def protocol_row(i, drive='A', line=None, gated=True):
    a, b, x = STOPS[i]
    row = {'drive': drive, 'line': i + 1 if line is None else line, 'sticker': str(50 + i),
           'role': 'fit', 'status': 'stop' if gated else 'no window', 'gated': gated}
    return row | ({'window_start': a, 'window_end': b, 'x': x, 'y': 0.0, 'yaw_deg': 0.0}
                  if gated else {})


def check(tmp_path, monkeypatch, capsys, cols, rows):
    """Run on camera data that is right in position and 0.5 deg off in heading while moving."""
    write(tmp_path / 'fits.csv', cols, rows)
    cam = []
    for k in range(701):
        t = k / 10
        i, s = int(t // 20), t % 20
        moving = s > 10
        cam.append({'t': t, 'x': 2 * i + (0.2 * (s - 10) if moving else 0) + 0.1265, 'y': 0.0,
                    'yaw': math.radians(0.5) if moving else ''})
    write(tmp_path / 'cam.csv', ['t', 'x', 'y', 'yaw'], cam)
    monkeypatch.setattr(sys, 'argv', ['check', str(tmp_path / 'fits.csv'),
                                      str(tmp_path / 'cam.csv')])
    chc.main()
    return capsys.readouterr().out


def test_both_csvs_give_the_same_numbers(tmp_path, monkeypatch, capsys):
    legacy = [{'stop': i, 't_start': a, 't_end': b, 'x': x, 'y': 0.0, 'yaw_deg': 0.0,
               'valid': True, 'sticker': 50 + i} for i, (a, b, x) in enumerate(STOPS)]
    outs = [check(tmp_path, monkeypatch, capsys, LEGACY, legacy),
            check(tmp_path, monkeypatch, capsys, PROTOCOL, [protocol_row(i) for i in range(4)])]
    for out in outs:
        assert len(re.findall(r'\([+-]0, [+-]0\) mm', out)) == 4 and out.count('cam1 heading error mean +0.50') == 3
    assert outs[0].splitlines()[-1] == outs[1].splitlines()[-1]
    assert 'bias +0.50 deg' in outs[0]


def test_no_leg_spans_an_ungated_placement(tmp_path, monkeypatch, capsys):
    rows = [protocol_row(0), protocol_row(1, gated=False), protocol_row(2), protocol_row(3)]
    out = check(tmp_path, monkeypatch, capsys, PROTOCOL, rows)
    assert 'A:1->A:3: not consecutive placements' in out
    assert out.count('cam1 heading error') == 1


def test_no_leg_joins_two_drives(tmp_path, monkeypatch, capsys):
    rows = [protocol_row(0), protocol_row(1), protocol_row(2, 'B', 3), protocol_row(3, 'B', 4)]
    out = check(tmp_path, monkeypatch, capsys, PROTOCOL, rows)
    assert 'A:2->B:3: not consecutive placements' in out
    assert out.count('cam1 heading error') == 2


def test_other_csv_is_refused(tmp_path, monkeypatch, capsys):
    with pytest.raises(SystemExit, match='neither'):
        check(tmp_path, monkeypatch, capsys, ['stop', 'x'], [{'stop': 1, 'x': 0}])
