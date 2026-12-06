#!/usr/bin/env python3
"""Localizer-free map poses at the still stops of driven bags, and the
survey->map registration they imply.

Two modes.

Protocol mode (the survey->map fit; every setting comes from the protocol):

    python3 still_stop_fits.py --protocol PROTOCOL.yaml --map MAP.yaml \\
        --bag DRIVE_NAME=BAG_DIR [--bag ...] --out-dir RECEIPT_DIR

Legacy mode (held-out localization drives, cam1 truth):

    python3 still_stop_fits.py BAG --map new_map.yaml [--start X,Y,YAW_DEG] \\
        [--stops stops.csv] [--out fits.csv] [--truth-out stops_truth.csv] \\
        [--registration-out survey_to_map.yaml]

A still window is a stretch where ``odometry/local`` reports |v| and |w| under
still_v / still_w for at least min_still seconds; trim seconds are dropped from
each end. In protocol mode the stretches are also cut at every label event, so a
window never straddles a START or END press. Each window gives ONE pooled fit
from its first `scans` scans after trim, matched against the map exactly as
``heading_from_scan.py`` does it (same likelihood field and extrinsic).

The search prior is chained: the previous gated stop's map pose composed with
the odometry motion since it,

    T_map,k = T_map,p (+) inverse(T_odom,p) (+) T_odom,k,

with odometry read at each window's first fitted scan. A stop with no gated stop
before it in its drive (the first stop always) has no prior and goes straight to
the wide search: the whole map, no prior (heading_from_scan.wide_search). A
stop whose prior-window fit fails the gate or lands on the window's edge is
re-fitted once by the wide search. A wide-search fit is gated only if it passes
the score gate AND the ambiguity test (no peak farther than ambiguity_dist m
scores within ambiguity_margin of the best). AMCL and the particle filter are
never read, not even as a seed. In legacy mode --start, if given, is the prior
for the first stop instead of the wide search.

Protocol mode labels placements from the operator's joystick presses on the
bag's own clock (START, END, CANCEL, SKIP buttons pinned in the protocol). A
placement's stop is the last still window wholly inside its START..END; other
windows are transit or unused and change nothing. Every planned placement gets
a receipt row, including missing, ambiguous and ungated ones. The receipt holds
the fit (position-only rigid least squares, each sticker once at the median of
its gated stops), its checks, SE(theta), and the shas that bind it. Faults
(missing or truncated bag, a DDS stall, a map that fails to load) are detected
before any fit and end the run with exit code 3 and a fault record.

Legacy ``--stops`` names the sticker under each stop by time: CSV header
``sticker,survey_x,survey_y,time`` (local HH:MM:SS or epoch seconds).
``--truth-out`` writes gated fits as a ``score_localizer.py`` truth CSV
(``t,x,y,yaw`` at 10 Hz across each stop, base_link, ``--truth-offset 0``).

A fit scoring below the gate (0.85) is a failed measurement, not a pose.
"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import os
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from heading_from_scan import (OccupancyMap, corner_test, file_sha256,  # noqa: E402
                               local_search, scan_to_local, wide_search)

# Settings with their legacy-mode defaults. Protocol mode reads every one of
# them from the protocol file and refuses a protocol that omits any.
SETTING_KEYS = {
    'ns': 'gosling1', 'scan_topic': 'lidar/scan_filtered', 'odom_topic': 'odometry/local',
    'min_still': 6.0, 'trim': 1.0, 'still_v': 0.02, 'still_w': 0.02, 'scans': 20,
    'gate': 0.85,
    'lidar_dx': 0.084, 'lidar_dy': 0.0, 'lidar_yaw': 0.0,
    'sigma_hit': 0.10, 'range_min': 0.15, 'range_max': 10.0,
    'prior_xy_range': 0.40, 'prior_xy_step': 0.05, 'prior_yaw_range': 12.0,
    'prior_yaw_step': 1.0, 'prior_coarse_stride': 4,
    'fine_xy_range': 0.06, 'fine_xy_step': 0.01, 'fine_yaw_range': 1.5, 'fine_yaw_step': 0.1,
    'wide_yaw_step': 1.0, 'wide_n_peaks': 20,
    'ambiguity_dist': None, 'ambiguity_margin': None,
    'split_windows_at_labels': False,
}
PROTOCOL_ONLY_KEYS = {'joy_topic', 'buttons', 'quadrant_split', 'pass',
                      'dds_min_rate_hz', 'dds_min_fraction'}


class Fault(Exception):
    """A pre-listed fault: the attempt is void, observable without any fit."""


def refuse(msg):
    """A setup error found before any bag is read (wrong code, pins, arguments,
    missing scipy): not a fault, no attempt is used; fix it and run the same bag."""
    print(f'REFUSED (no attempt used): {msg}', file=sys.stderr)
    sys.exit(2)


# ------------------------------------------------------------------ poses ---
def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a (+) b for 2-D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def chained_prior(map_p, odom_p, odom_k):
    """T_map,k = T_map,p (+) inverse(T_odom,p) (+) T_odom,k."""
    return compose(compose(map_p, inverse(odom_p)), odom_k)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# -------------------------------------------------------------------- bag ---
def read_bag(bag, ns, scan_topic, odom_topic='odometry/local', joy_topic=None):
    """odometry (t, x, y, yaw, |v_xy|, w), [(t, LaserScan)], joy [(stamp, recv, buttons)],
    and a summary (duration, counts) for the fault checks."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy, LaserScan

    p = f'/{ns.strip("/")}'
    odom_t, scan_t = f'{p}/{odom_topic.strip("/")}', f'{p}/{scan_topic.strip("/")}'
    joy_t = f'{p}/{joy_topic.strip("/")}' if joy_topic else None
    r = rosbag2_py.SequentialReader()
    try:
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
               rosbag2_py.ConverterOptions('', ''))
        meta = r.get_metadata()
    except Exception as e:  # noqa: BLE001 - any open failure is the same fault
        raise Fault(f'{bag}: bag cannot be opened ({e})') from e
    have = {m.name for m in r.get_all_topics_and_types()}
    for t in (odom_t, scan_t):
        if t not in have:
            raise Fault(f'{bag}: no {t}')
    if joy_t and joy_t not in have:
        raise Fault(f'{bag}: joy topic absent ({joy_t}): no label record')
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in (odom_t, scan_t, joy_t) if t]))
    odom, scans, joy = [], [], []
    try:
        while r.has_next():
            topic, data, recv = r.read_next()
            if topic == odom_t:
                m = deserialize_message(data, Odometry)
                s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                tw = m.twist.twist
                odom.append((s, m.pose.pose.position.x, m.pose.pose.position.y,
                             yaw_q(m.pose.pose.orientation), math.hypot(tw.linear.x, tw.linear.y),
                             tw.angular.z))
            elif topic == scan_t:
                m = deserialize_message(data, LaserScan)
                scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))
            else:
                m = deserialize_message(data, Joy)
                joy.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, recv * 1e-9,
                            tuple(int(b) for b in m.buttons)))
    except Exception as e:  # noqa: BLE001 - a read that dies mid-bag is a truncated bag
        raise Fault(f'{bag}: read failed after {len(odom)} odom / {len(scans)} scans ({e})') from e
    if not odom or not scans:
        raise Fault(f'{bag}: {len(odom)} {odom_t} and {len(scans)} {scan_t} messages')
    summary = {'duration_s': meta.duration.nanoseconds * 1e-9,
               'start_ns': meta.starting_time.nanoseconds,
               'n_odom': len(odom), 'n_scans': len(scans), 'n_joy': len(joy),
               'topics': [odom_t, scan_t] + ([joy_t] if joy_t else [])}
    return np.array(sorted(odom)), sorted(scans, key=lambda s: s[0]), joy, summary


def bag_files_sha256(bag):
    """sha256 of every file in the bag directory (or of the file itself)."""
    if os.path.isfile(bag):
        return {os.path.basename(bag): file_sha256(bag)}
    return {f: file_sha256(os.path.join(bag, f)) for f in sorted(os.listdir(bag))
            if os.path.isfile(os.path.join(bag, f))}


# ----------------------------------------------------------- still windows ---
def still_windows(odom, v, w, min_len, trim, cuts=()):
    """Trimmed still windows (a, b). A still stretch is split at every time in
    `cuts` that falls between two of its samples; each piece must last min_len."""
    still = (np.abs(odom[:, 4]) < v) & (np.abs(odom[:, 5]) < w)
    cuts = np.sort(np.asarray(cuts, dtype=float))
    out, i, n = [], 0, len(odom)
    while i < n:
        if not still[i]:
            i += 1
            continue
        j = i
        while (j + 1 < n and still[j + 1]
               and not np.any((cuts > odom[j, 0]) & (cuts <= odom[j + 1, 0]))):
            j += 1
        if odom[j, 0] - odom[i, 0] >= min_len:
            out.append((odom[i, 0] + trim, odom[j, 0] - trim))
        i = j + 1
    return out


def odom_at(odom, t):
    k = int(np.clip(np.searchsorted(odom[:, 0], t), 0, len(odom) - 1))
    return odom[k, 1:4]


# ------------------------------------------------------------------ labels ---
LABEL_CLOCK_BOUND_S = 0.5


def label_events(joy, buttons):
    """Rising edges of the pinned buttons: [(t, kind, stamp, recv)], time-sorted.

    t is the Joy header stamp, the clock odometry and scans are stamped on. If
    every Joy stamp in the drive is zero, the bag receive time is used for all
    of them instead; the two clocks are never mixed in one drive."""
    roles = {int(v): k for k, v in buttons.items()}
    header = any(stamp > 0 for stamp, _, _ in joy)
    prev, out = {}, []
    for stamp, recv, btns in joy:
        for idx, kind in roles.items():
            now = btns[idx] if idx < len(btns) else 0
            if now and not prev.get(idx, 0):
                out.append({'t': stamp if header else recv, 'kind': kind,
                            'stamp': stamp, 'recv': recv,
                            'clock': 'header' if header else 'receive'})
            prev[idx] = now
    return sorted(out, key=lambda e: e['t'])


def label_clock_problem(events):
    """Why the drive's labels cannot be trusted on the bag clock, or ''."""
    if not events or events[0]['clock'] == 'receive':
        return ''
    bad = [e for e in events if e['stamp'] <= 0
           or abs(e['recv'] - e['stamp']) > LABEL_CLOCK_BOUND_S]
    if bad:
        return (f'{len(bad)} label event(s) with a zero stamp or |receive - stamp| > '
                f'{LABEL_CLOCK_BOUND_S} s')
    return ''


def placements_from_events(events, n_lines):
    """Card lines -> placements, by the pinned state machine.

    START opens the current line; END closes it (one placement, next line); CANCEL
    drops an open placement and the same line is used again; SKIP marks the
    current line skipped (closing any open placement first) and moves on. A START
    while one is open restarts that same line from the new press (one car is on
    one spot, so placements never overlap). END or CANCEL with nothing open is
    recorded and changes nothing. A START left open at the end has no END: that
    line is 'no_end'. Lines never reached are 'not_reached'; placements beyond the
    last line are 'unplanned'."""
    lines = [{'line': i, 'status': 'not_reached'} for i in range(n_lines)]
    unplanned, anomalies = [], []
    cur, open_t = 0, None
    for e in events:
        k, t = e['kind'], e['t']
        if k == 'start':
            if open_t is not None:
                anomalies.append({'t': t, 'what': f'START again: line restarted (was opened at {open_t:.3f})'})
            open_t = t
        elif k == 'end':
            if open_t is None:
                anomalies.append({'t': t, 'what': 'END with no open placement (ignored)'})
                continue
            rec = {'start': open_t, 'end': t, 'status': 'placed'}
            if cur < n_lines:
                lines[cur].update(rec)
                cur += 1
            else:
                unplanned.append(rec)
            open_t = None
        elif k == 'cancel':
            if open_t is None:
                anomalies.append({'t': t, 'what': 'CANCEL with no open placement (ignored)'})
            else:
                anomalies.append({'t': t, 'what': f'placement opened at {open_t:.3f} cancelled'})
                lines[min(cur, n_lines - 1)].setdefault('cancelled', []).append([open_t, t])
            open_t = None
        elif k == 'skip':
            if open_t is not None:
                anomalies.append({'t': t, 'what': f'SKIP closed the placement opened at {open_t:.3f}'})
                open_t = None
            if cur < n_lines:
                lines[cur].update(status='skipped', skip_t=t)
                cur += 1
            else:
                anomalies.append({'t': t, 'what': 'SKIP past the last line (ignored)'})
    if open_t is not None and cur < n_lines:
        lines[cur].update(status='no_end', start=open_t)
    elif open_t is not None:
        anomalies.append({'t': open_t, 'what': 'START past the last line, never ended'})
    return lines, unplanned, anomalies


# -------------------------------------------------------------------- fit ---
def fit_window(occ, scans, scan_t, a, b, prior, cfg, ext):
    """One pooled fit of window [a, b]. Returns the fit record (no chaining)."""
    sel = np.nonzero((scan_t >= a) & (scan_t <= b))[0][:cfg['scans']]
    rec = {'n_scans': int(len(sel)), 'prior': None, 'method': None, 'prior_fit': None,
           'wide': None, 'x': None, 'y': None, 'yaw_deg': None, 'score': None,
           'edge': None, 'gated': False, 'reason': ''}
    if len(sel) < cfg['scans']:
        rec['reason'] = f'only {len(sel)} scans in the window (need {cfg["scans"]})'
        return rec, None
    t_fit = float(scan_t[sel[0]])
    pts = np.vstack([scan_to_local(scans[i][1], cfg['range_min'], cfg['range_max'], 1)
                     for i in sel])
    fine = (cfg['fine_xy_range'], cfg['fine_xy_step'], cfg['fine_yaw_range'], cfg['fine_yaw_step'])
    if prior is not None:
        yaw0 = math.degrees(prior[2])
        rec['prior'] = [float(prior[0]), float(prior[1]), wrap_deg(yaw0)]
        s, x, y, yw = local_search(occ, pts[::cfg['prior_coarse_stride']], float(prior[0]),
                                   float(prior[1]), yaw0, cfg['prior_xy_range'],
                                   cfg['prior_xy_step'], cfg['prior_yaw_range'],
                                   cfg['prior_yaw_step'], ext)
        s, x, y, yw = local_search(occ, pts, x, y, yw, *fine, ext)
        edge = (abs(x - prior[0]) > cfg['prior_xy_range'] - cfg['prior_xy_step']
                or abs(y - prior[1]) > cfg['prior_xy_range'] - cfg['prior_xy_step']
                or abs(yw - yaw0) > cfg['prior_yaw_range'] - cfg['prior_yaw_step'])
        rec['prior_fit'] = {'x': x, 'y': y, 'yaw_deg': wrap_deg(yw), 'score': s, 'edge': bool(edge)}
        if s >= cfg['gate'] and not edge:
            rec.update(method='prior', x=x, y=y, yaw_deg=wrap_deg(yw), score=s, edge=False,
                       gated=True)
            return rec, t_fit
        rec['reason'] = 'prior fit on the window edge' if edge else 'prior fit below the gate'
    if cfg['ambiguity_dist'] is None or cfg['ambiguity_margin'] is None:
        rec['method'] = 'none'
        rec['reason'] = (rec['reason'] + '; ' if rec['reason'] else '') + \
            'no prior and no ambiguity rule set: wide search not run'
        return rec, t_fit
    w = wide_search(occ, pts, ext, yaw_step=cfg['wide_yaw_step'], n_peaks=cfg['wide_n_peaks'],
                    dist=cfg['ambiguity_dist'], margin=cfg['ambiguity_margin'], fine=fine)
    rec['wide'] = w
    rec['method'] = 'prior->wide' if prior is not None else 'wide'
    win = w['winner']
    if win is None:
        rec['reason'] += '; wide search found no peak'
        return rec, t_fit
    rec.update(x=win['x'], y=win['y'], yaw_deg=win['yaw_deg'], score=win['score'])
    if win['score'] < cfg['gate']:
        rec['reason'] = 'wide fit below the gate'
    elif w['ambiguous']:
        rec['reason'] = (f'wide fit ambiguous: a peak {w["competitor_dist_m"]:.2f} m away scores '
                         f'{w["competitor"]["score"]:.4f} vs {win["score"]:.4f}')
    else:
        rec['gated'], rec['reason'] = True, ''
    return rec, t_fit


def fit_drive(occ, odom, scans, windows, cfg, ext, start=None):
    """Fit `windows` (time order) with the chained prior. Returns one record each."""
    scan_t = np.array([s[0] for s in scans])

    def first_scan_t(a, b):
        sel = np.nonzero((scan_t >= a) & (scan_t <= b))[0]
        return float(scan_t[sel[0]]) if len(sel) else a

    # (map pose, odom pose, label) of the previous gated stop. Legacy --start is
    # the map pose during the first window, so it seeds the chain there.
    anchor = None
    if start is not None and windows:
        anchor = (np.array(start), odom_at(odom, first_scan_t(*windows[0])), 'start')
    out = []
    for a, b in windows:
        prior = (chained_prior(anchor[0], anchor[1], odom_at(odom, first_scan_t(a, b)))
                 if anchor is not None else None)
        rec, t_fit = fit_window(occ, scans, scan_t, a, b, prior, cfg, ext)
        rec.update(t_start=a, t_end=b, t_fit=t_fit, prior_from=anchor[2] if anchor else None)
        if rec['gated']:
            anchor = (np.array([rec['x'], rec['y'], math.radians(rec['yaw_deg'])]),
                      odom_at(odom, t_fit), 'previous gated stop')
        out.append(rec)
    return out


def fit_rigid(src, dst):
    """dst ~= R(th) src + t (least squares); returns th, t, residuals."""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src - ms, dst - md
    th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = md - rot @ ms
    return th, t, dst - (src @ rot.T + t)


def rotation_se(src, res):
    """SE(theta) = sigma / sqrt(sum |p~|^2), sigma^2 = sum |r|^2 / (2n - 3)."""
    n = len(src)
    if 2 * n - 3 <= 0:
        return None, f'n = {n}: 2n - 3 <= 0'
    p = src - src.mean(0)
    den = float((p ** 2).sum())
    if den <= 0:
        return None, 'survey positions coincide'
    sigma = math.sqrt(float((res ** 2).sum()) / (2 * n - 3))
    return sigma / math.sqrt(den), ''


def quadrant(x, y, split):
    if abs(x - split) < 1e-9 or abs(y - split) < 1e-9:
        return None
    return ('N' if y > split else 'S') + ('E' if x > split else 'W')


def read_survey(path):
    with open(path) as fh:
        return {str(int(r['world_blob_id'])): (float(r['x']), float(r['y']))
                for r in csv.DictReader(fh)}


def sha_text(text):
    return hashlib.sha256(text.encode()).hexdigest()


# ----------------------------------------------------------- protocol mode ---
def load_protocol(path):
    with open(path) as fh:
        proto = yaml.safe_load(fh)
    st = proto.get('settings', {})
    missing = [k for k in list(SETTING_KEYS) + sorted(PROTOCOL_ONLY_KEYS) if k not in st]
    if missing:
        refuse(f'{path}: settings missing {missing}')
    extra = [k for k in st if k not in SETTING_KEYS and k not in PROTOCOL_ONLY_KEYS]
    if extra:
        refuse(f'{path}: unknown settings {extra}')
    st_fit = {str(i) for q in proto['stickers']['fit'].values() for i in q}
    st_chk = {str(i) for i in proto['stickers']['check'].values()}
    roles = {(str(p['sticker']), p['role']) for d in proto['drives'] for p in d['placements']}
    if ({k for k, r in roles if r == 'fit'} != st_fit or {k for k, r in roles if r == 'check'} != st_chk
            or st_fit & st_chk):
        refuse(f'{path}: stickers: and the roles in drives: disagree')
    for k in ('yaml_sha256', 'image_sha256', 'mask_sha256'):
        if not proto.get('map', {}).get(k):
            refuse(f'{path}: map.{k} is not pinned; pin the map before any attempt')
    return proto


def check_code_pins(proto):
    """The protocol pins this tool's files; refuse to run other code under it."""
    pins = proto.get('code', {})
    have = {'heading_from_scan_sha256': file_sha256(os.path.join(HERE, 'heading_from_scan.py')),
            'still_stop_fits_sha256': file_sha256(os.path.join(HERE, 'still_stop_fits.py'))}
    bad = {k: (pins.get(k), v) for k, v in have.items() if pins.get(k) != v}
    if bad:
        refuse(f'code differs from the protocol pins: {bad}')
    try:
        head = subprocess.run(['git', '-C', HERE, 'rev-parse', 'HEAD'], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        head = None
    return dict(have, git_head=head, commit_pinned=pins.get('commit'))


def run_protocol(args):
    proto_path = os.path.abspath(args.protocol)
    proto = load_protocol(proto_path)
    cfg = dict(proto['settings'])
    code = check_code_pins(proto)
    for done in ('receipt.yaml', 'fault_record.yaml'):
        if os.path.exists(os.path.join(args.out_dir, done)):
            refuse(f'{args.out_dir} already holds {done}: every run gets a new --out-dir')
    os.makedirs(args.out_dir, exist_ok=True)
    faults = []

    survey_path = proto['survey']['path']
    if file_sha256(survey_path) != proto['survey']['sha256']:
        refuse(f'{survey_path}: sha256 differs from the protocol pin; condition (iii\') fails')
    survey = read_survey(survey_path)

    bags = dict(b.split('=', 1) for b in args.bag)
    drives = proto['drives']
    unknown = sorted(set(bags) - {d['name'] for d in drives})
    if unknown:
        refuse(f'--bag names not in the protocol: {unknown}')

    try:
        import scipy  # noqa: F401 - the exact likelihood field and the wide search need it
    except ImportError:
        refuse('scipy is not installed: the 0.85 gate is defined on the exact likelihood field')
    pin = proto['map']
    if file_sha256(args.map) != pin['yaml_sha256']:
        refuse(f'{args.map}: yaml sha256 differs from the protocol\'s pinned map')
    try:
        occ = OccupancyMap(args.map, cfg['sigma_hit'])
        corners = corner_test(occ)
        if not corners['pass']:
            raise Fault(f'map convention test failed: {corners}')
    except (SystemExit, Fault, OSError, KeyError, ValueError) as e:
        faults.append({'fault': 'map fails to load', 'evidence': str(e)})
        occ = None
    if occ is not None and (occ.load_record['image_sha256'] != pin['image_sha256']
                            or occ.load_record['mask_sha256'] != pin['mask_sha256']):
        refuse('map image or occupied-mask sha256 differs from the protocol\'s pinned map')

    loaded = {}
    for d in drives:
        name = d['name']
        if name not in bags:
            faults.append({'fault': 'bag missing', 'drive': name, 'evidence': 'no --bag given'})
            continue
        try:
            odom, scans, joy, summ = read_bag(bags[name], cfg['ns'], cfg['scan_topic'],
                                              cfg['odom_topic'], cfg['joy_topic'])
        except Fault as e:
            faults.append({'fault': 'bag missing or truncated', 'drive': name, 'evidence': str(e)})
            continue
        need = cfg['dds_min_fraction'] * summ['duration_s'] * cfg['dds_min_rate_hz']
        if summ['n_scans'] < need:
            faults.append({'fault': 'DDS stall', 'drive': name,
                           'evidence': f'{summ["n_scans"]} scans < {need:.1f} '
                                       f'({cfg["dds_min_fraction"]} x {summ["duration_s"]:.1f} s x '
                                       f'{cfg["dds_min_rate_hz"]} Hz)'})
            continue
        loaded[name] = (odom, scans, joy, summ)

    if faults:
        rec = {'protocol': proto_path, 'protocol_sha256': file_sha256(proto_path), 'code': code,
               'faults': faults, 'verdict': 'FAULTED: attempt void, no fit computed'}
        path = os.path.join(args.out_dir, 'fault_record.yaml')
        with open(path, 'w') as fh:
            yaml.safe_dump(rec, fh, sort_keys=False)
        print(f'FAULT: {faults}\n-> {path}', file=sys.stderr)
        return 3

    ext = (cfg['lidar_dx'], cfg['lidar_dy'], cfg['lidar_yaw'])
    rows, label_log, align_log, drive_recs = [], [], [], []
    for d in drives:
        name = d['name']
        odom, scans, joy, summ = loaded[name]
        plan = d['placements']
        events = label_events(joy, cfg['buttons'])
        lines, unplanned, anomalies = placements_from_events(events, len(plan))
        void = label_clock_problem(events)
        for e in events:
            label_log.append({'drive': name, **e})
            align_log.append({'drive': name, 'kind': e['kind'], 'stamp': e['stamp'],
                              'recv': e['recv'], 'recv_minus_stamp': e['recv'] - e['stamp']})
        cuts = [e['t'] for e in events] if cfg['split_windows_at_labels'] else []
        wins = still_windows(odom, cfg['still_v'], cfg['still_w'], cfg['min_still'], cfg['trim'], cuts)
        placed = [ln for ln in lines if ln['status'] == 'placed']
        wclass = []
        for a, b in wins:
            inside = [ln['line'] for ln in placed if ln['start'] <= a and b <= ln['end']]
            cross = [ln['line'] for ln in placed
                     if not (b < ln['start'] or a > ln['end']) and ln['line'] not in inside]
            wclass.append({'t_start': a, 't_end': b, 'inside': inside, 'crosses': cross})
        stops = {}
        if not void:
            for ln in placed:
                cand = [i for i, w in enumerate(wclass) if w['inside'] == [ln['line']]]
                if cand:
                    stops[ln['line']] = cand[-1]
        order = sorted(stops.items(), key=lambda kv: wclass[kv[1]]['t_start'])
        fits = fit_drive(occ, odom, scans, [(wclass[i]['t_start'], wclass[i]['t_end'])
                                            for _, i in order], cfg, ext) if order else []
        fit_by_line = {ln: f for (ln, _), f in zip(order, fits)}
        for i, w in enumerate(wclass):
            w['use'] = ('stop' if i in stops.values() else
                        'crosses a boundary' if w['crosses'] else
                        'earlier window in the placement' if w['inside'] else 'transit')
        for ln, p in zip(lines, plan):
            sid = str(p['sticker'])
            sx, sy = survey[sid]
            f = fit_by_line.get(ln['line'])
            status = (f'void ({void})' if void and ln['status'] == 'placed'
                      else ln['status'] if ln['status'] != 'placed'
                      else 'stop' if f is not None else 'no window')
            rows.append({
                'drive': name, 'line': ln['line'], 'sticker': sid, 'role': p['role'],
                'quadrant': quadrant(sx, sy, cfg['quadrant_split']),
                'survey_x': sx, 'survey_y': sy, 'status': status,
                'label_start': ln.get('start'), 'label_end': ln.get('end'),
                'cancelled': ln.get('cancelled'),
                'window_start': f['t_start'] if f else None, 'window_end': f['t_end'] if f else None,
                't_fit': f['t_fit'] if f else None, 'n_scans': f['n_scans'] if f else None,
                'prior_from': f['prior_from'] if f else None, 'prior': f['prior'] if f else None,
                'method': f['method'] if f else None,
                'wide_used': bool(f and f['method'] in ('wide', 'prior->wide')),
                'prior_fit': f['prior_fit'] if f else None,
                'wide': f['wide'] if f else None,
                'x': f['x'] if f else None, 'y': f['y'] if f else None,
                'yaw_deg': f['yaw_deg'] if f else None, 'score': f['score'] if f else None,
                'gated': bool(f and f['gated']), 'reason': f['reason'] if f else status,
                'residual_m': None})
        drive_recs.append({'name': name, 'bag': os.path.abspath(bags[name]),
                           'bag_sha256': bag_files_sha256(bags[name]), **summ,
                           'n_label_events': len(events), 'void': void,
                           'anomalies': anomalies, 'unplanned_placements': unplanned,
                           'windows': wclass})

    fit = registration(rows, cfg)
    label_path = os.path.join(args.out_dir, 'label_record.json')
    align_path = os.path.join(args.out_dir, 'label_alignment.json')
    with open(label_path, 'w') as fh:
        json.dump({'buttons': cfg['buttons'], 'events': label_log}, fh, indent=1)
    with open(align_path, 'w') as fh:
        json.dump({'clock': 'Joy header stamp (the clock odometry and scans are stamped on); '
                            'bag receive time kept per event as the cross-check',
                   'events': align_log}, fh, indent=1)
    receipt = {
        'what': 'survey -> map fit receipt (MATH_SPEC v1.18 section 0.11 item 7, new-map branch)',
        'protocol': proto_path, 'protocol_sha256': file_sha256(proto_path),
        'code': code, 'settings': cfg,
        'survey': {'path': os.path.abspath(survey_path), 'sha256': file_sha256(survey_path),
                   'matches_pin': True},
        'map': occ.load_record, 'corner_test': corners,
        'label_record': {'path': label_path, 'sha256': file_sha256(label_path),
                         'alignment_path': align_path, 'alignment_sha256': file_sha256(align_path)},
        'drives': drive_recs, 'fit': fit, 'rows': rows,
        'not_computed': {
            'heading_informed_theta': 'no survey-frame heading is recorded at a placement',
            'localizer_fits': 'no localizer is read by this tool (AMCL/PF never used)',
            'per_bag_fits': 'none predeclared on the new map'},
    }
    path = os.path.join(args.out_dir, 'receipt.yaml')
    with open(path, 'w') as fh:
        yaml.safe_dump(json.loads(json.dumps(receipt, default=float)), fh, sort_keys=False)
    csv_path = os.path.join(args.out_dir, 'receipt_rows.csv')
    keys = ['drive', 'line', 'sticker', 'role', 'quadrant', 'survey_x', 'survey_y', 'status',
            'label_start', 'label_end', 'window_start', 'window_end', 't_fit', 'n_scans',
            'method', 'wide_used', 'x', 'y', 'yaw_deg', 'score', 'gated', 'residual_m', 'reason']
    with open(csv_path, 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=keys, extrasaction='ignore')
        wr.writeheader()
        wr.writerows(rows)
    print_summary(rows, fit)
    print(f'-> {path}\n   sha256 {file_sha256(path)}\n-> {csv_path}')
    return 0


def registration(rows, cfg):
    """Position-only rigid fit over gated fit stickers (each once, at the median of
    its gated stops), check residuals, SE(theta) and the pass conditions."""
    pts = {}
    for r in rows:
        if r['gated']:
            pts.setdefault((r['role'], r['sticker']), []).append((r['x'], r['y']))
    med = {k: np.median(np.array(v), axis=0) for k, v in pts.items()}
    surv = {(r['role'], r['sticker']): (r['survey_x'], r['survey_y'], r['quadrant']) for r in rows}
    fit_ids = sorted(k for k in med if k[0] == 'fit')
    chk_ids = sorted(k for k in med if k[0] == 'check')
    pc = cfg['pass']
    out = {'n_fit_gated': len(fit_ids), 'n_check_gated': len(chk_ids),
           'fit_stickers': [k[1] for k in fit_ids], 'check_stickers': [k[1] for k in chk_ids]}
    quads = {}
    for k in fit_ids:
        q = surv[k][2]
        quads[q or 'on the line'] = quads.get(q or 'on the line', 0) + 1
    out['fit_per_quadrant'] = quads
    if len(fit_ids) < 2:
        out.update(theta_rad=None, reason='fewer than two gated fit stickers', verdict='FAIL')
        return out
    src = np.array([surv[k][:2] for k in fit_ids])
    dst = np.array([med[k] for k in fit_ids])
    th, t, res = fit_rigid(src, dst)
    rms = float(np.sqrt((res ** 2).sum(1).mean()))
    se, se_why = rotation_se(src, res)
    base = max(float(np.hypot(*(a - b))) for a in src for b in src)
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    resid = {}
    for k in fit_ids + chk_ids:
        p = rot @ np.array(surv[k][:2]) + t
        resid[k] = float(np.hypot(*(med[k] - p)))
    for r in rows:
        k = (r['role'], r['sticker'])
        if r['gated']:
            p = rot @ np.array([r['survey_x'], r['survey_y']]) + t
            r['residual_m'] = float(math.hypot(r['x'] - p[0], r['y'] - p[1]))
    iv = (len(fit_ids) >= pc['min_fit_stickers']
          and all(quads.get(q, 0) >= pc['min_fit_per_quadrant'] for q in ('NE', 'NW', 'SE', 'SW'))
          and base >= pc['min_baseline_m'] and rms <= pc['max_rms_m'])
    v = (len(chk_ids) >= pc['min_check_stickers']
         and all(resid[k] <= pc['max_check_residual_m'] for k in chk_ids))
    out.update(theta_rad=th, theta_deg=math.degrees(th), tx=float(t[0]), ty=float(t[1]),
               theta_se_rad=se, theta_se_deg=math.degrees(se) if se is not None else None,
               theta_se_missing=se_why or None, rms_m=rms, baseline_m=base,
               fit_residual_m={k[1]: resid[k] for k in fit_ids},
               check_residual_m={k[1]: resid[k] for k in chk_ids},
               condition_iv=bool(iv), condition_v=bool(v),
               verdict='PASS' if iv and v else 'FAIL')
    return out


def print_summary(rows, fit):
    print(f'\n{"drive":>12} {"ln":>3} {"stk":>4} {"role":>5} {"status":>12} {"method":>11} '
          f'{"x":>7} {"y":>7} {"yaw":>7} {"score":>6} gated  reason')
    for r in rows:
        num = (lambda v, f: f.format(v) if v is not None else '-')
        print(f'{r["drive"]:>12} {r["line"]:3d} {r["sticker"]:>4} {r["role"]:>5} '
              f'{r["status"][:12]:>12} {str(r["method"])[:11]:>11} {num(r["x"], "{:+7.3f}"):>7} '
              f'{num(r["y"], "{:+7.3f}"):>7} {num(r["yaw_deg"], "{:+7.2f}"):>7} '
              f'{num(r["score"], "{:6.3f}"):>6} {"yes" if r["gated"] else "no":>5}  {r["reason"]}')
    if fit.get('theta_rad') is None:
        print(f'\nno registration: {fit.get("reason")}')
        return
    print(f'\nsurvey -> map: theta {fit["theta_deg"]:+.3f} deg (SE {fit["theta_se_deg"]}), '
          f't ({fit["tx"]:+.4f}, {fit["ty"]:+.4f}) m, rms {1000 * fit["rms_m"]:.1f} mm, '
          f'baseline {fit["baseline_m"]:.2f} m, {fit["n_fit_gated"]} fit / '
          f'{fit["n_check_gated"]} check stickers, per quadrant {fit["fit_per_quadrant"]}')
    print(f'condition (iv\') {fit["condition_iv"]}, (v\') {fit["condition_v"]} -> {fit["verdict"]}')


# ------------------------------------------------------------- legacy mode ---
def parse_time(text, day):
    text = text.strip()
    try:
        return float(text)
    except ValueError:
        h, m, s = (int(v) for v in text.split(':'))
        local = dt.datetime.combine(day, dt.time(h, m, s)).astimezone()
        return local.timestamp()


def run_legacy(args):
    cfg = dict(SETTING_KEYS)
    for k in ('ns', 'scan_topic', 'min_still', 'trim', 'still_v', 'still_w', 'scans',
              'lidar_dx', 'lidar_dy', 'lidar_yaw', 'sigma_hit', 'range_min', 'range_max',
              'ambiguity_dist', 'ambiguity_margin'):
        cfg[k] = getattr(args, k)
    cfg['gate'] = args.min_score
    cfg['prior_xy_range'], cfg['prior_yaw_range'] = args.xy_range, args.yaw_range
    start = None
    if args.start:
        sx, sy, syaw = (float(v) for v in args.start.split(','))
        start = np.array([sx, sy, math.radians(syaw)])
    ext = (cfg['lidar_dx'], cfg['lidar_dy'], cfg['lidar_yaw'])
    occ = OccupancyMap(args.map, cfg['sigma_hit'])
    odom, scans, _, _ = read_bag(args.bag, cfg['ns'], cfg['scan_topic'])
    wins = still_windows(odom, cfg['still_v'], cfg['still_w'], cfg['min_still'], cfg['trim'])
    if not wins:
        sys.exit('no still stop found; check --still-v/--still-w/--min-still')
    print(f'{len(odom)} odometry samples, {len(scans)} scans, {len(wins)} still stops '
          f'(>= {cfg["min_still"]:g} s)')
    fits = fit_drive(occ, odom, scans, wins, cfg, ext, start=start)
    for k, f in enumerate(fits):
        f['stop'] = k
        f['valid'] = int(f['gated'])
        f['edge'] = int(bool(f['prior_fit'] and f['prior_fit']['edge']))
        p = f['prior'] or [None, None, None]
        f['prior_x'], f['prior_y'], f['prior_yaw_deg'] = p

    if args.stops:
        day = dt.datetime.fromtimestamp(odom[0, 0]).date()
        with open(args.stops) as fh:
            srows = list(csv.DictReader(fh))
        for r in srows:
            t = parse_time(r['time'], day)
            cand = [f for f in fits if f['t_start'] - 1 <= t <= f['t_end'] + 1]
            if not cand:
                near = min(fits, key=lambda f: min(abs(f['t_start'] - t), abs(f['t_end'] - t)))
                gap = min(abs(near['t_start'] - t), abs(near['t_end'] - t))
                cand = [near] if gap <= args.match_tol else []
            if not cand:
                print(f'sticker {r["sticker"]} at {r["time"]}: no still stop within '
                      f'{args.match_tol:g} s', file=sys.stderr)
                continue
            f = cand[0]
            if 'sticker' in f:
                print(f'stop {f["stop"]} matched twice ({f["sticker"]}, {r["sticker"]}); '
                      'keeping the first', file=sys.stderr)
                continue
            f.update(sticker=r['sticker'], survey_x=float(r['survey_x']),
                     survey_y=float(r['survey_y']))

    t0 = odom[0, 0]
    num = (lambda v, f: f.format(v) if v is not None else '-')
    print(f'\n{"stop":>4} {"t":>7} {"dur":>5} {"prior x,y,yaw":>24} {"fit x,y,yaw":>24} '
          f'{"score":>6} {"method":>11} sticker')
    for f in fits:
        flag = '' if f['valid'] else f' NOT GATED ({f["reason"]})'
        print(f'{f["stop"]:4d} {f["t_start"] - t0:7.1f} {f["t_end"] - f["t_start"]:5.1f} '
              f'{num(f["prior_x"], "{:+7.3f}")},{num(f["prior_y"], "{:+7.3f}")},'
              f'{num(f["prior_yaw_deg"], "{:+7.1f}")} '
              f'{num(f["x"], "{:+7.3f}")},{num(f["y"], "{:+7.3f}")},{num(f["yaw_deg"], "{:+7.2f}")} '
              f'{num(f["score"], "{:6.3f}")} {str(f["method"]):>11} {f.get("sticker", "")}{flag}')

    keys = ['stop', 't_start', 't_end', 'n_scans', 'prior_x', 'prior_y', 'prior_yaw_deg',
            'x', 'y', 'yaw_deg', 'score', 'valid', 'edge', 'method', 'sticker', 'survey_x',
            'survey_y']
    with open(args.out, 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=keys, extrasaction='ignore')
        wr.writeheader()
        wr.writerows(fits)
    print(f'\n-> {args.out}')

    good = [f for f in fits if f['valid'] and 'sticker' in f]
    by_sticker = {}
    for f in good:
        by_sticker.setdefault(f['sticker'], []).append(f)
    for sid, fs in by_sticker.items():
        if len(fs) > 1:
            dxy = max(math.hypot(a['x'] - b['x'], a['y'] - b['y']) for a in fs for b in fs)
            dyw = max(abs(wrap_deg(a['yaw_deg'] - b['yaw_deg'])) for a in fs for b in fs)
            print(f'loop closure on sticker {sid}: {len(fs)} stops agree to {1000 * dxy:.0f} mm, '
                  f'{dyw:.2f} deg')

    if len(by_sticker) >= 2:
        src = np.array([[f['survey_x'], f['survey_y']] for f in good])
        dst = np.array([[f['x'], f['y']] for f in good])
        th, t, res = fit_rigid(src, dst)
        rms = float(np.sqrt((res ** 2).sum(1).mean()))
        print(f'\nsurvey -> map: rotate {math.degrees(th):+.2f} deg, translate '
              f'({t[0]:+.4f}, {t[1]:+.4f}) m, {len(good)} stops on '
              f'{len(by_sticker)} stickers, residual rms {1000 * rms:.0f} mm')
        for f, e in zip(good, res):
            print(f'  sticker {f["sticker"]:>4} stop {f["stop"]}: residual '
                  f'({1000 * e[0]:+.0f}, {1000 * e[1]:+.0f}) mm')
        if len(by_sticker) == 2:
            print('  only two stickers: the fit has no redundancy, so the residuals measure '
                  'nothing but the placement scatter within each sticker')
        if args.registration_out:
            with open(args.registration_out, 'w') as fh:
                yaml.safe_dump({'theta_rad': float(th), 'theta_deg': math.degrees(th),
                                'tx': float(t[0]), 'ty': float(t[1]),
                                'stops': len(good), 'stickers': len(by_sticker),
                                'sticker_ids': sorted(str(k) for k in by_sticker),
                                'rms_m': rms, 'map': os.path.abspath(args.map),
                                'map_sha256': occ.load_record['yaml_sha256'],
                                'map_image': occ.load_record['image'],
                                'map_image_sha256': occ.load_record['image_sha256'],
                                'map_resolution': occ.resolution,
                                'map_origin': list(occ.origin),
                                'mask_sha256': occ.load_record['mask_sha256'],
                                'bag': os.path.abspath(args.bag),
                                'stops_csv': os.path.abspath(args.stops),
                                'start': args.start,
                                # what the fit can have seen: this script reads only these
                                # two topics, so no localizer pose enters it
                                'topics_read': [f'/{cfg["ns"].strip("/")}/odometry/local',
                                                f'/{cfg["ns"].strip("/")}/'
                                                f'{cfg["scan_topic"].strip("/")}'],
                                'pose_source': 'scan-to-map fits at still stops; prior chained '
                                               'from the previous gated stop on odometry/local'},
                               fh, sort_keys=False)
            print(f'-> {args.registration_out}')
    elif args.stops:
        print('\nfewer than two stickers with a valid fit: no registration')

    if args.truth_out:
        with open(args.truth_out, 'w') as fh:
            fh.write('t,x,y,yaw\n')
            for f in fits:
                if f['valid']:
                    for t in np.arange(f['t_start'], f['t_end'], 0.1):
                        fh.write(f'{t:.3f},{f["x"]:.4f},{f["y"]:.4f},'
                                 f'{math.radians(f["yaw_deg"]):.5f}\n')
        print(f'-> {args.truth_out} (base_link; score with --truth-offset 0)')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?', help='legacy mode: one bag')
    ap.add_argument('--map', required=True)
    ap.add_argument('--protocol', help='protocol YAML: every setting comes from it')
    ap.add_argument('--bag', dest='bags_named', action='append', default=[],
                    metavar='DRIVE=BAG', help='protocol mode: one per drive the protocol names')
    ap.add_argument('--out-dir', help='protocol mode: receipt directory')
    ap.add_argument('--start', help='legacy: X,Y,YAW_DEG prior for the first stop '
                                    '(omit to use the wide search)')
    ap.add_argument('--ns', default=SETTING_KEYS['ns'])
    ap.add_argument('--scan-topic', default=SETTING_KEYS['scan_topic'])
    ap.add_argument('--stops', help='CSV sticker,survey_x,survey_y,time')
    ap.add_argument('--out', default='still_stop_fits.csv')
    ap.add_argument('--truth-out', help='write valid fits as a score_localizer.py truth CSV')
    ap.add_argument('--registration-out', help='write the survey->map transform (YAML)')
    ap.add_argument('--min-still', type=float, default=SETTING_KEYS['min_still'], help='seconds')
    ap.add_argument('--trim', type=float, default=SETTING_KEYS['trim'],
                    help='seconds dropped at each end')
    ap.add_argument('--still-v', type=float, default=SETTING_KEYS['still_v'], help='m/s')
    ap.add_argument('--still-w', type=float, default=SETTING_KEYS['still_w'], help='rad/s')
    ap.add_argument('--scans', type=int, default=SETTING_KEYS['scans'], help='scans per stop')
    ap.add_argument('--xy-range', type=float, default=SETTING_KEYS['prior_xy_range'],
                    help='coarse +- m around the prior')
    ap.add_argument('--yaw-range', type=float, default=SETTING_KEYS['prior_yaw_range'],
                    help='coarse +- deg')
    ap.add_argument('--min-score', type=float, default=SETTING_KEYS['gate'])
    ap.add_argument('--ambiguity-dist', type=float, default=None,
                    help='m; with --ambiguity-margin enables the wide search')
    ap.add_argument('--ambiguity-margin', type=float, default=None, help='score units')
    ap.add_argument('--match-tol', type=float, default=30.0, help='seconds')
    ap.add_argument('--lidar-dx', type=float, default=SETTING_KEYS['lidar_dx'])
    ap.add_argument('--lidar-dy', type=float, default=SETTING_KEYS['lidar_dy'])
    ap.add_argument('--lidar-yaw', type=float, default=SETTING_KEYS['lidar_yaw'])
    ap.add_argument('--sigma-hit', type=float, default=SETTING_KEYS['sigma_hit'])
    ap.add_argument('--range-min', type=float, default=SETTING_KEYS['range_min'])
    ap.add_argument('--range-max', type=float, default=SETTING_KEYS['range_max'])
    args = ap.parse_args()
    if args.protocol:
        if args.bag or not args.bags_named or not args.out_dir:
            ap.error('--protocol takes --bag DRIVE=BAG (repeatable) and --out-dir, no positional bag')
        args.bag = args.bags_named
        return run_protocol(args)
    if not args.bag:
        ap.error('legacy mode needs a positional BAG (or use --protocol)')
    return run_legacy(args)


if __name__ == '__main__':
    sys.exit(main())
