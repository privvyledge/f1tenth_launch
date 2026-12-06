"""Offline tests for the survey->map fit tooling (no ROS, synthetic maps and scans).

    python3 -m pytest -q scripts/live_runs/test_still_stop_fits.py
"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import heading_from_scan as hfs  # noqa: E402
import still_stop_fits as ssf  # noqa: E402

RES = 0.05
EXT = (0.0842, 0.0, 0.0)


def write_map(tmp, occ, origin=(-3.0, -2.0, 0.0), name='m'):
    """occ: bool (H, W), row 0 = top. Writes a P5 PGM + map_server yaml."""
    h, w = occ.shape
    img = np.where(occ, 0, 254).astype(np.uint8)
    pgm = tmp / f'{name}.pgm'
    pgm.write_bytes(f'P5\n{w} {h}\n255\n'.encode() + img.tobytes())
    yml = tmp / f'{name}.yaml'
    yml.write_text(f'image: {name}.pgm\nresolution: {RES}\norigin: [{origin[0]}, {origin[1]}, '
                   f'{origin[2]}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(yml)


def room(asym=True, h=80, w=120):
    occ = np.zeros((h, w), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    if asym:
        occ[10:30, 20] = True   # a wall stub
        occ[60, 70:100] = True  # a shelf
        occ[40:45, 50:55] = True  # a box
    return occ


def raycast(m, x, y, yaw_deg, n=360, rmax=10.0):
    """Synthetic LaserScan from base_link pose (x, y, yaw) with the EXT lidar offset."""
    yaw = math.radians(yaw_deg)
    lx, ly = x + EXT[0] * math.cos(yaw), y + EXT[0] * math.sin(yaw)
    angs = -math.pi + np.arange(n) * (2 * math.pi / n)
    rng = np.zeros(n)
    for i, a in enumerate(angs):
        for r in np.arange(0.1, rmax, 0.005):
            px, py = lx + r * math.cos(yaw + a), ly + r * math.sin(yaw + a)
            rr, cc = m.world_to_cell(px, py)
            if not (0 <= rr < m.height and 0 <= cc < m.width) or m.occupied[rr, cc]:
                rng[i] = r
                break
    return SimpleNamespace(ranges=rng, angle_min=-math.pi, angle_increment=2 * math.pi / n,
                           range_min=0.05, range_max=rmax)


@pytest.fixture
def amap(tmp_path):
    return hfs.OccupancyMap(write_map(tmp_path, room(True)), 0.10)


def pts_at(m, x, y, yaw):
    return hfs.scan_to_local(raycast(m, x, y, yaw), 0.15, 10.0, 1)


def test_score_grid_equals_score_pose(amap):
    pts = pts_at(amap, -1.0, 0.3, 20.0)
    rng = np.random.default_rng(0)
    for yaw in (0.0, 37.0, -123.0):
        g = hfs.score_grid(amap, pts, yaw, *EXT)
        for _ in range(40):
            r, c = int(rng.integers(amap.height)), int(rng.integers(amap.width))
            x, y = amap.cell_to_world(r, c)
            assert g[r, c] == pytest.approx(hfs.score_pose(amap, pts, x, y, yaw, *EXT), abs=1e-9)


def test_local_search_equals_loop(amap):
    pts = pts_at(amap, 0.4, -0.2, -60.0)[::3]

    def loop(x0, y0, yaw0, xr, xs, yr, ys):
        best = (-1.0, x0, y0, yaw0)
        offs = np.arange(-xr, xr + 1e-9, xs)
        for yaw in np.arange(yaw0 - yr, yaw0 + yr + 1e-9, ys):
            for dx in offs:
                for dy in offs:
                    s = hfs.score_pose(amap, pts, x0 + dx, y0 + dy, yaw, *EXT)
                    if s > best[0]:
                        best = (s, x0 + dx, y0 + dy, yaw)
        return best

    a = loop(0.5, -0.1, -57.0, 0.15, 0.05, 4.0, 1.0)
    b = hfs.local_search(amap, pts, 0.5, -0.1, -57.0, 0.15, 0.05, 4.0, 1.0, EXT)
    assert b[0] == pytest.approx(a[0], abs=1e-12)
    assert b[1:] == pytest.approx(a[1:], abs=1e-12)


def test_corner_test_and_load_record(amap, tmp_path):
    ct = hfs.corner_test(amap)
    assert ct['pass'] and len(ct['corners']) == 4
    # bottom-left cell centre is origin + half a cell
    bl = [c for c in ct['corners'] if c['pixel_row_col'] == [amap.height - 1, 0]][0]
    assert bl['matcher_xy'] == pytest.approx([-3.0 + RES / 2, -2.0 + RES / 2], abs=1e-12)
    rec = amap.load_record
    assert rec['width'] == 120 and rec['height'] == 80 and len(rec['mask_sha256']) == 64
    shifted = hfs.OccupancyMap(write_map(tmp_path, room(True), origin=(-3.0, -1.95, 0.0),
                                         name='s'), 0.10)
    assert shifted.load_record['mask_sha256'] != rec['mask_sha256']


def test_nonzero_origin_yaw_refused(tmp_path):
    with pytest.raises(SystemExit):
        hfs.OccupancyMap(write_map(tmp_path, room(True), origin=(-3.0, -2.0, 0.1)), 0.10)


def test_wide_search_finds_pose_and_flags_symmetry(tmp_path):
    fine = (0.06, 0.01, 1.5, 0.1)
    m = hfs.OccupancyMap(write_map(tmp_path, room(True)), 0.10)
    w = hfs.wide_search(m, pts_at(m, -1.2, 0.35, 30.0), EXT, yaw_step=1.0, n_peaks=20,
                        dist=0.5, margin=0.05, fine=fine)
    assert math.hypot(w['winner']['x'] + 1.2, w['winner']['y'] - 0.35) < 0.03
    assert abs(ssf.wrap_deg(w['winner']['yaw_deg'] - 30.0)) < 0.5
    assert w['ambiguous'] is False and w['gap'] > 0.05
    # a plain rectangle is 180-degree symmetric: the mirrored pose scores the same
    sym = hfs.OccupancyMap(write_map(tmp_path, room(False), name='sym'), 0.10)
    w2 = hfs.wide_search(sym, pts_at(sym, -1.2, 0.35, 30.0), EXT, yaw_step=1.0, n_peaks=20,
                         dist=0.5, margin=0.05, fine=fine)
    assert w2['ambiguous'] is True


def test_still_windows_cut_at_labels():
    t = np.arange(0, 20, 0.1)
    odom = np.zeros((len(t), 6))
    odom[:, 0] = t
    odom[(t > 9.95) & (t < 10.45), 4] = 0.5  # moving 10.0-10.4
    assert ssf.still_windows(odom, 0.02, 0.02, 5.0, 1.0) == [
        pytest.approx((1.0, 8.9)), pytest.approx((11.5, 18.9))]
    cut = ssf.still_windows(odom, 0.02, 0.02, 5.0, 1.0, cuts=[3.05])
    assert len(cut) == 2 and cut[0][0] == pytest.approx(4.1)  # 0..3.0 is too short; 3.1..9.9 kept


def ev(*seq):
    return [{'t': float(i), 'kind': k} for i, k in enumerate(seq)]


def test_placements_state_machine():
    lines, unpl, anom = ssf.placements_from_events(
        ev('start', 'end', 'start', 'cancel', 'start', 'end', 'skip', 'end'), 4)
    assert [ln['status'] for ln in lines] == ['placed', 'placed', 'skipped', 'not_reached']
    assert lines[1]['start'] == 4.0 and lines[1]['cancelled'] == [[2.0, 3.0]]
    assert any('END with no open' in a['what'] for a in anom)
    lines, _, anom = ssf.placements_from_events(ev('start', 'start', 'end'), 2)
    assert lines[0]['start'] == 1.0 and lines[0]['status'] == 'placed'  # restarted
    assert lines[1]['status'] == 'not_reached' and 'restarted' in anom[0]['what']
    lines, unpl, _ = ssf.placements_from_events(ev('start', 'end', 'start'), 1)
    assert lines[0]['status'] == 'placed' and not unpl
    lines, _, _ = ssf.placements_from_events(ev('start', 'end', 'start'), 2)
    assert lines[1]['status'] == 'no_end'


def test_label_events_rising_edges():
    btn = {'start': 0, 'end': 1, 'cancel': 2, 'skip': 3}
    joy = [(1.0, 1.1, (0, 0, 0, 0)), (2.0, 2.1, (1, 0, 0, 0)), (2.1, 2.2, (1, 0, 0, 0)),
           (3.0, 3.1, (0, 1, 0, 0)), (3.5, 3.6, (0, 0, 0, 0))]
    e = ssf.label_events(joy, btn)
    assert [(x['kind'], x['t'], x['clock']) for x in e] == [('start', 2.0, 'header'),
                                                           ('end', 3.0, 'header')]
    assert ssf.label_clock_problem(e) == ''
    # all-zero stamps: receive time for every event, never mixed
    e0 = ssf.label_events([(0.0, r, b) for _, r, b in joy], btn)
    assert [x['t'] for x in e0] == [2.1, 3.1] and ssf.label_clock_problem(e0) == ''
    # one zero stamp among real ones, or a stamp far from receive time: labels void
    bad = joy[:3] + [(0.0, 3.1, (0, 1, 0, 0))]
    assert ssf.label_clock_problem(ssf.label_events(bad, btn))
    late = joy[:3] + [(3.0, 4.0, (0, 1, 0, 0))]
    assert ssf.label_clock_problem(ssf.label_events(late, btn))


def test_chained_prior_identity():
    map_p, odom_p = np.array([1.0, 2.0, 0.3]), np.array([-0.5, 0.2, 1.1])
    assert ssf.chained_prior(map_p, odom_p, odom_p) == pytest.approx(map_p)
    step = np.array([0.4, -0.1, 0.2])
    odom_k = ssf.compose(odom_p, step)
    assert ssf.chained_prior(map_p, odom_p, odom_k) == pytest.approx(ssf.compose(map_p, step))


def test_registration_recovers_transform_and_conditions():
    rng = np.random.default_rng(1)
    th, t = math.radians(5.2), np.array([-0.11, -0.13])
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    rows = []
    quad_pts = {'NE': (1.0, 1.0), 'NW': (-1.0, 1.0), 'SE': (1.0, -1.0), 'SW': (-1.0, -1.0)}
    for q, (qx, qy) in quad_pts.items():
        for k in range(4):
            s = np.array([qx + 0.3 * k, qy - 0.2 * k])
            p = rot @ s + t + rng.normal(0, 0.01, 2)
            rows.append({'role': 'fit', 'sticker': f'{q}{k}', 'survey_x': s[0], 'survey_y': s[1],
                         'quadrant': q, 'gated': True, 'x': p[0], 'y': p[1]})
        s = np.array([qx * 0.5, qy * 0.5])
        p = rot @ s + t
        rows.append({'role': 'check', 'sticker': f'{q}c', 'survey_x': s[0], 'survey_y': s[1],
                     'quadrant': q, 'gated': True, 'x': p[0], 'y': p[1]})
    cfg = {'pass': {'min_fit_stickers': 10, 'min_fit_per_quadrant': 2, 'min_baseline_m': 2.5,
                    'max_rms_m': 0.10, 'min_check_stickers': 3, 'max_check_residual_m': 0.15}}
    f = ssf.registration(rows, cfg)
    assert f['theta_rad'] == pytest.approx(th, abs=math.radians(0.3))
    assert [f['tx'], f['ty']] == pytest.approx(list(t), abs=0.01)
    assert f['verdict'] == 'PASS' and f['theta_se_rad'] > 0
    src = np.array([[r['survey_x'], r['survey_y']] for r in rows if r['role'] == 'fit'])
    res_n = len(src)
    assert f['n_fit_gated'] == res_n == 16


def test_protocol_end_to_end(tmp_path, monkeypatch):
    """Synthetic drive: 4 card lines (one cancelled then redone after a nudge, one
    skipped), joystick labels, chained prior, wide first stop, receipt rows."""
    import yaml
    m = hfs.OccupancyMap(write_map(tmp_path, room(True)), 0.10)
    th, tr = math.radians(4.0), np.array([-0.5, 0.2])
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    survey = {'1': (-1.0, 0.0), '2': (0.5, 0.3), '3': (0.0, -0.6), '4': (1.2, 0.5)}
    (tmp_path / 'survey.csv').write_text(
        'world_blob_id,x,y\n' + ''.join(f'{k},{v[0]},{v[1]}\n' for k, v in survey.items()))
    odom_off = np.array([0.3, -0.2, 0.5])  # odom frame != map frame
    # timeline: (sticker or None, still from, still to); stops at 2 have a nudge
    plan = [('1', 0, 10), ('2', 14, 18), ('2', 19, 27), ('4', 31, 39)]
    t = np.arange(0, 42, 1 / 30)
    moving = np.ones(len(t), bool)
    for sid, a, b in plan:
        moving[(t >= a) & (t <= b)] = False
    odom, scans, joy = [], [], []
    yaws = {'1': 10.0, '2': -40.0, '4': 95.0}
    cache = {}
    for ti, mv in zip(t, moving):
        cur = next(((sid, a, b) for sid, a, b in plan if a <= ti <= b), None)
        if cur:
            sid = cur[0]
            p = rot @ np.array(survey[sid]) + tr
            nudge = 0.08 if (sid == '2' and cur[1] == 14) else 0.0
            mp = np.array([p[0] + nudge, p[1], math.radians(yaws[sid])])
        else:
            mp = np.array([0.0, 0.0, 0.0])
        op = ssf.compose(ssf.inverse(odom_off), mp)
        odom.append((ti, op[0], op[1], op[2], 0.5 if mv else 0.0, 0.0))
        if cur and int(ti * 30) % 3 == 0:
            key = (round(mp[0], 3), round(mp[1], 3), round(mp[2], 3))
            if key not in cache:
                cache[key] = raycast(m, mp[0], mp[1], math.degrees(mp[2]))
            scans.append((ti, cache[key]))
    # buttons: START 0, END 1, CANCEL 2, SKIP 3
    presses = [(0.5, 0), (9.0, 1), (14.5, 0), (16.0, 2), (16.5, 0), (26.0, 1), (29.0, 3),
               (32.0, 0), (38.5, 1)]
    for pt, b in presses:
        btn = [0, 0, 0, 0]
        btn[b] = 1
        joy += [(pt, pt + 0.01, tuple(btn)), (pt + 0.1, pt + 0.11, (0, 0, 0, 0))]
    summ = {'duration_s': 42.0, 'start_ns': 0, 'n_odom': len(odom), 'n_scans': len(scans),
            'n_joy': len(joy), 'topics': []}
    monkeypatch.setattr(ssf, 'read_bag', lambda *a, **k: (np.array(odom), scans, joy, summ))
    settings = dict(ssf.SETTING_KEYS, min_still=5.0, lidar_dx=EXT[0], ambiguity_dist=0.5,
                    ambiguity_margin=0.03, split_windows_at_labels=True, joy_topic='joy',
                    buttons={'start': 0, 'end': 1, 'cancel': 2, 'skip': 3}, quadrant_split=0.0,
                    dds_min_rate_hz=1.0, dds_min_fraction=0.8,
                    **{'pass': {'min_fit_stickers': 2, 'min_fit_per_quadrant': 0,
                                'min_baseline_m': 0.5, 'max_rms_m': 0.10,
                                'min_check_stickers': 0, 'max_check_residual_m': 0.15}})
    here = os.path.dirname(os.path.abspath(__file__))
    mp = str(tmp_path / 'm.yaml')
    proto = {'map': {'yaml_sha256': hfs.file_sha256(mp), 'image_sha256': m.load_record['image_sha256'],
                     'mask_sha256': m.load_record['mask_sha256']},
             'stickers': {'fit': {'a': [1, 2, 4]}, 'check': {'a': 3}},
             'code': {'heading_from_scan_sha256': hfs.file_sha256(os.path.join(here, 'heading_from_scan.py')),
                      'still_stop_fits_sha256': hfs.file_sha256(os.path.join(here, 'still_stop_fits.py'))},
             'survey': {'path': str(tmp_path / 'survey.csv'),
                        'sha256': hfs.file_sha256(str(tmp_path / 'survey.csv'))},
             'settings': settings,
             'drives': [{'name': 'd1', 'placements': [
                 {'sticker': 1, 'role': 'fit'}, {'sticker': 2, 'role': 'fit'},
                 {'sticker': 3, 'role': 'check'}, {'sticker': 4, 'role': 'fit'}]}]}
    pp = tmp_path / 'proto.yaml'
    pp.write_text(yaml.safe_dump(proto))
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag' / 'metadata.yaml').write_text('synthetic\n')
    args = SimpleNamespace(protocol=str(pp), map=str(tmp_path / 'm.yaml'),
                           bag=[f'd1={tmp_path / "bag"}'],
                           out_dir=str(tmp_path / 'out'))
    assert ssf.run_protocol(args) == 0
    with pytest.raises(SystemExit) as again:  # a second run into the same dir is refused
        ssf.run_protocol(args)
    assert again.value.code == 2
    rec = yaml.safe_load((tmp_path / 'out' / 'receipt.yaml').read_text())
    rows = rec['rows']
    assert [r['status'] for r in rows] == ['stop', 'stop', 'skipped', 'stop']
    assert rows[0]['method'] == 'wide' and rows[1]['method'] == 'prior'
    assert all(r['gated'] for r in rows if r['status'] == 'stop')
    # the line-2 stop is the post-nudge window (19..27), not the earlier one
    assert rows[1]['window_start'] == pytest.approx(20.0, abs=0.05)
    p2 = rot @ np.array(survey['2']) + tr
    assert math.hypot(rows[1]['x'] - p2[0], rows[1]['y'] - p2[1]) < 0.03
    assert rec['fit']['theta_deg'] == pytest.approx(4.0, abs=1.0)
    assert rec['corner_test']['pass'] and rec['label_record']['sha256']
