"""cam1_truth.py: the registration may be a plain fit YAML or a protocol receipt."""
import math
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cam1_truth  # noqa: E402

FIT = {'theta_rad': math.pi / 2, 'tx': 1.0, 'ty': -2.0, 'rms_m': 0.02}


def run(tmp_path, monkeypatch, reg):
    cam, out, path = tmp_path / 'cam.csv', tmp_path / 'truth.csv', tmp_path / 'reg.yaml'
    t = np.arange(0, 3, 0.05)
    cam.write_text('stamp,obstacles.len,obstacles.0.position.x,obstacles.0.position.y\n' + ''.join(
        f'{ti},1,{0.5 * ti},0.0\n' for ti in t))
    path.write_text(yaml.safe_dump(reg))
    monkeypatch.setattr(sys, 'argv', ['cam1_truth.py', str(cam), '--registration', str(path),
                                      '--out', str(out), '--assume-forward'])
    cam1_truth.main()
    return np.genfromtxt(out, delimiter=',', names=True)


@pytest.mark.parametrize('reg, stickers', [
    ({**FIT, 'stickers': 3}, 3),
    ({'what': 'receipt', 'fit': {**FIT, 'n_fit_gated': 11, 'verdict': 'PASS'}}, 11),
], ids=['registration', 'receipt'])
def test_both_forms_give_the_same_truth(tmp_path, monkeypatch, capsys, reg, stickers):
    r = run(tmp_path, monkeypatch, reg)
    assert f'over {stickers} stickers' in capsys.readouterr().out
    np.testing.assert_allclose(r['x'], 1.0, atol=1e-4)          # survey +x is map +y
    np.testing.assert_allclose(r['y'], -2.0 + 0.5 * r['t'], atol=1e-4)
    assert np.nanmedian(r['yaw']) == pytest.approx(math.pi / 2, abs=1e-3)


@pytest.mark.parametrize('fit', [
    {**FIT, 'n_fit_gated': 11, 'verdict': 'FAIL'},
    {'theta_rad': None, 'n_fit_gated': 1, 'verdict': 'FAIL'}])
def test_failed_receipt_is_refused(tmp_path, monkeypatch, fit):
    with pytest.raises(SystemExit, match='did not pass'):
        run(tmp_path, monkeypatch, {'fit': fit})
    assert not (tmp_path / 'truth.csv').exists()
