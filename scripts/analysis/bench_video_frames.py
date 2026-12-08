#!/usr/bin/env python3
"""Cut one frame per servo step out of a bench-sweep video.

The sweep is recorded as one continuous overhead video while
``bench_servo_sweep.py --log`` writes a row per commanded step (``step,
wall_time,servo``). This script pairs the two and writes, per step, the frame
from the middle of that step's hold, plus a ``photo,servo`` map that
``bench_photo_angles.py --map`` reads as it reads photos.

The phone's clock and the robot's clock are not synchronised, so the video's
start time on the robot clock is *fitted*:

1. Pass 1 decodes the video at a low rate (``--sync-fps``) and small size and
   measures the two wheel angles in every frame with the same tape-strip code
   ``bench_photo_angles.py`` uses.
2. For each candidate start time within ``--search`` seconds of a coarse
   anchor, the logged servo command at every frame is regressed against the
   mean wheel angle. The start time with the best R^2 wins. The large jumps
   back to centre make the peak sharp; the script reports the runner-up peak
   so an ambiguous fit is visible.
3. Pass 2 seeks to each step's mid-hold time and writes that frame at full
   resolution.

The coarse anchor is ``--video-start`` (robot-clock time of video t=0, as an
epoch or ISO time with a UTC offset) or, without it, the video's own creation
time tag. On 2026-12-05 the operator read the video timer against the wall
clock: 00:15:20 at ~22:35 and 00:20:55 at ~22:40 EST, i.e. a start near
2026-12-05T22:19:20-05:00 to within a minute.

Orientation: ffmpeg applies the file's rotation tag, as a phone gallery does.
``--rotate`` then turns the picture clockwise so the car's front is at the
top, which ``bench_photo_angles.py`` requires. Check with ``--preview T``
first: it writes the frame at video time T and its strip overlay, then exits.

Outputs in OUT_DIR:
    frames/step###_<servo>.jpg   one full-resolution frame per step
    frame_map.csv                photo,servo for bench_photo_angles.py --map
    steps.csv                    per step: hold, frame time, and the median and
                                 spread of each wheel's angle over the settled
                                 hold from pass 1 (a moving wheel or a slipped
                                 ruler shows up as spread)
    samples.csv                  every pass-1 measurement and the fitted command
    sync.txt                     the fitted start, R^2, slope, runner-up

Usage:
    python3 bench_video_frames.py VIDEO --log sweep_log.csv --out OUT_DIR \\
        --video-start 2026-12-05T22:19:20-05:00 --void-steps 46 --rotate 90
    python3 bench_video_frames.py VIDEO --rotate 90 --preview 300 --out OUT_DIR
    python3 bench_photo_angles.py OUT_DIR/frames --map OUT_DIR/frame_map.csv \\
        --out angles.csv --debug-dir overlays/
"""

import argparse
import csv
import datetime as dt
import json
import math
import os
import re
import subprocess
import sys
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_photo_angles import PRESETS, add_roi_args, measure_bgr  # noqa: E402


def probe(video):
    """(display width, display height, duration s, creation epoch or None)."""
    out = subprocess.run(
        # Full sections: -show_entries section names differ between ffprobe versions.
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_streams',
         '-show_format', '-of', 'json', video],
        check=True, capture_output=True, text=True).stdout
    info = json.loads(out)
    st = info['streams'][0]
    w, h = int(st['width']), int(st['height'])
    rot = 0
    for sd in st.get('side_data_list', []) or []:
        if 'rotation' in sd:
            rot = int(float(sd['rotation']))
    rot = rot or int(float((st.get('tags') or {}).get('rotate', 0)))
    if rot % 180:
        w, h = h, w
    fmt = info.get('format', {})
    dur = float(st.get('duration') or fmt.get('duration'))
    tags = {k.lower(): v for k, v in (fmt.get('tags') or {}).items()}
    created = None
    for key in ('com.apple.quicktime.creationdate', 'creation_time'):
        if key in tags:
            created = parse_time(tags[key])
            print(f'video tag {key} = {tags[key]}')
            break
    return w, h, dur, created


def parse_time(s):
    """Epoch seconds from an epoch number or an ISO time with a UTC offset."""
    try:
        return float(s)
    except ValueError:
        pass
    s = s.strip().replace('Z', '+00:00')
    # iPhone QuickTime tags write the offset as -0500; Python 3.10's
    # fromisoformat only accepts -05:00.
    s = re.sub(r'([+-]\d{2})(\d{2})$', r'\1:\2', s)
    t = dt.datetime.fromisoformat(s)
    if t.tzinfo is None:
        sys.exit(f'time {s!r} has no UTC offset; add one, e.g. -05:00')
    return t.timestamp()


def rotate(img, cw):
    k = {0: None, 90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
         270: cv2.ROTATE_90_COUNTERCLOCKWISE}[cw]
    return img if k is None else cv2.rotate(img, k)


def sync_frames(video, w, h, fps, side):
    """Yield (video time, small BGR frame) at `fps`, long side `side` px."""
    s = side / max(w, h)
    sw, sh = int(round(w * s / 2)) * 2, int(round(h * s / 2)) * 2
    cmd = ['ffmpeg', '-v', 'error', '-i', video, '-vf', f'fps={fps},scale={sw}:{sh}',
           '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-']
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    n = sw * sh * 3
    i = 0
    try:
        while True:
            buf = p.stdout.read(n)
            if len(buf) < n:
                break
            yield i / fps, np.frombuffer(buf, np.uint8).reshape(sh, sw, 3)
            i += 1
    finally:
        p.stdout.close()
        p.wait()


def grab(video, t):
    """Full-resolution frame at video time t, rotation tag applied."""
    out = subprocess.run(['ffmpeg', '-v', 'error', '-ss', f'{t:.3f}', '-i', video,
                          '-frames:v', '1', '-f', 'image2pipe', '-vcodec', 'png', '-'],
                         check=True, capture_output=True).stdout
    img = cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f'no frame at t={t:.3f} s')
    return img


def read_log(path, void):
    rows = []
    with open(path) as fh:
        for r in csv.DictReader(fh):
            if int(r['step']) in void:
                continue
            rows.append((int(r['step']), float(r['wall_time']), float(r['servo'])))
    rows.sort(key=lambda r: r[1])
    return rows


def command_at(walls, servos, t):
    """Logged servo command in force at robot times t (nan before the first row)."""
    i = np.searchsorted(walls, t, side='right') - 1
    out = np.full(t.shape, np.nan)
    ok = i >= 0
    out[ok] = servos[i[ok]]
    return out


def fit_offset(tv, ang, walls, servos, centre, half, step):
    """Grid-search the robot time of video t=0. Returns (offsets, r2, slopes)."""
    offs = np.arange(centre - half, centre + half + step / 2, step)
    r2 = np.full(offs.shape, np.nan)
    slope = np.full(offs.shape, np.nan)
    for k, o in enumerate(offs):
        x = command_at(walls, servos, o + tv)
        ok = ~np.isnan(x)
        if ok.sum() < 20 or np.ptp(x[ok]) == 0:
            continue
        xa, ya = x[ok], ang[ok]
        b, a = np.polyfit(xa, ya, 1)
        res = ya - (a + b * xa)
        r2[k] = 1 - res.var() / ya.var()
        slope[k] = b
    return offs, r2, slope


def runner_up(offs, r2, best, excl):
    far = np.abs(offs - offs[best]) > excl
    if not far.any() or np.all(np.isnan(r2[far])):
        return None
    k = np.nanargmax(np.where(far, r2, np.nan))
    return offs[k], r2[k]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('video')
    ap.add_argument('--log', help='bench_servo_sweep.py --log CSV (step,wall_time,servo)')
    ap.add_argument('--out', required=True, help='output directory')
    ap.add_argument('--video-start', help='coarse robot-clock time of video t=0 '
                    '(epoch, or ISO with UTC offset); default: the video creation tag')
    ap.add_argument('--search', type=float, default=120.0,
                    help='search +/- this many seconds around the coarse start')
    ap.add_argument('--fixed-start', action='store_true',
                    help='use --video-start as is, no fit')
    ap.add_argument('--void-steps', default='', help='comma-separated log steps to drop')
    ap.add_argument('--rotate', type=int, default=0, choices=(0, 90, 180, 270),
                    help='clockwise turn after the file rotation tag, to put the front on top')
    ap.add_argument('--preview', type=float, metavar='T',
                    help='write the frame at video time T and its overlay, then exit')
    ap.add_argument('--sync-fps', type=float, default=5.0)
    ap.add_argument('--sync-side', type=int, default=1280,
                    help='long side of pass-1 frames, px')
    ap.add_argument('--settle', type=float, default=0.7,
                    help='seconds after a command before its hold counts as settled')
    ap.add_argument('--end-guard', type=float, default=0.3,
                    help='seconds before the next command excluded from the hold statistics')
    ap.add_argument('--colour', default='blue', choices=sorted(PRESETS))
    ap.add_argument('--hsv', nargs=6, type=int, metavar=('HLO', 'SLO', 'VLO', 'HHI', 'SHI', 'VHI'),
                    help='custom HSV range instead of --colour (pale, glare-lit tape needs a '
                    'lower saturation floor: the 2026-12-05 video needs 100 30 110 125 255 255)')
    ap.add_argument('--min-aspect', type=float, default=5.0,
                    help='the 2026-12-05 floor reference strip needs 3.0 (aspect 3.2-4.7)')
    ap.add_argument('--min-len-frac', type=float, default=0.06)
    ap.add_argument('--max-frame-rot', type=float, default=30.0)
    add_roi_args(ap)
    args = ap.parse_args()
    if bool(args.roi_left) != bool(args.roi_right):
        sys.exit('--roi-left and --roi-right go together')
    fixed = bool(args.roi_left)

    os.makedirs(args.out, exist_ok=True)
    ranges = ([(tuple(args.hsv[:3]), tuple(args.hsv[3:]))] if args.hsv
              else PRESETS[args.colour])
    w, h, dur, created = probe(args.video)
    print(f'video {w}x{h} (as displayed), {dur:.1f} s')
    m_args = SimpleNamespace(max_side=args.sync_side, min_aspect=args.min_aspect,
                             min_len_frac=args.min_len_frac,
                             max_frame_rot=args.max_frame_rot, debug_dir=args.out,
                             roi_left=args.roi_left, roi_right=args.roi_right,
                             roi_ref=args.roi_ref)

    if args.preview is not None:
        img = rotate(grab(args.video, args.preview), args.rotate)
        name = f'preview_{args.preview:.1f}.jpg'
        cv2.imwrite(os.path.join(args.out, name), img)
        try:
            m = measure_bgr(img, ranges, m_args, 'overlay_' + name)
            print(f'FL {m["left_deg"]:+.2f}  FR {m["right_deg"]:+.2f}  '
                  f'{"ref" if fixed else "chassis"} {m["chassis_img_deg"]:+.1f} deg from image-up'
                  + (f'  edge rms {m["edge_rms_px"]} px' if fixed else ''))
            if fixed:
                print('fixed camera: check in the overlay that the red box holds the LEFT '
                      'wheel strip and the car front is at the top')
            elif not m['chassis_behind']:
                print(f'UPSIDE DOWN: the chassis strip is above the wheels; '
                      f'use --rotate {(args.rotate + 180) % 360}')
        except ValueError as e:
            print(f'strips not measurable: {e}')
        print(f'wrote {os.path.join(args.out, name)}; the car front must be at the top')
        return

    if not args.log:
        sys.exit('--log is required unless --preview')
    void = {int(s) for s in args.void_steps.split(',') if s.strip()}
    rows = read_log(args.log, void)
    walls = np.array([r[1] for r in rows])
    servos = np.array([r[2] for r in rows])

    coarse = parse_time(args.video_start) if args.video_start else created
    if coarse is None:
        sys.exit('no --video-start and no creation tag in the video')

    # Pass 1: wheel angles at a low rate.
    m_args.debug_dir = None
    samples = []
    n_fail = n_upside = 0
    for t, img in sync_frames(args.video, w, h, args.sync_fps, args.sync_side):
        try:
            m = measure_bgr(rotate(img, args.rotate), ranges, m_args)
            samples.append((t, m['left_deg'], m['right_deg'], m['chassis_img_deg']))
            n_upside += not m['chassis_behind']
        except ValueError:
            n_fail += 1
        if (len(samples) + n_fail) % 500 == 0:
            print(f'  pass 1: {t:7.1f} / {dur:.0f} s, {n_fail} frames unmeasurable')
    if len(samples) < 50:
        sys.exit(f'only {len(samples)} measurable frames ({n_fail} failed); '
                 'check --rotate and --colour with --preview')
    if not fixed and n_upside > len(samples) / 2:
        sys.exit(f'{n_upside} of {len(samples)} frames have the chassis strip above the '
                 f'wheels, i.e. upside down (wheel labels swapped); use '
                 f'--rotate {(args.rotate + 180) % 360}')
    if n_upside:
        print(f'WARNING: {n_upside} frames look upside down; check their strips')
    S = np.array(samples)
    tv, fl, fr = S[:, 0], S[:, 1], S[:, 2]
    mean_ang = (fl + fr) / 2
    print(f'pass 1: {len(S)} frames measured, {n_fail} unmeasurable')

    # Fit the start time: coarse grid, then fine around the best.
    if args.fixed_start:
        start, r2b, slope, alt = coarse, float('nan'), float('nan'), None
    else:
        offs, r2, sl = fit_offset(tv, mean_ang, walls, servos, coarse, args.search, 0.5)
        if np.all(np.isnan(r2)):
            sys.exit('no candidate start overlaps the log; widen --search or fix --video-start')
        k = int(np.nanargmax(r2))
        alt = runner_up(offs, r2, k, 3.0)
        f_offs, f_r2, f_sl = fit_offset(tv, mean_ang, walls, servos, offs[k], 1.0, 0.02)
        j = int(np.nanargmax(f_r2))
        start, r2b, slope = f_offs[j], f_r2[j], f_sl[j]
        np.savetxt(os.path.join(args.out, 'sync_scan.csv'),
                   np.column_stack([offs - coarse, r2]), delimiter=',',
                   header='offset_from_coarse_s,r2', comments='', fmt='%.3f')
    cmd = command_at(walls, servos, start + tv)

    lines = [f'coarse start   {coarse:.3f}  ({dt.datetime.fromtimestamp(coarse).astimezone()})',
             f'fitted start   {start:.3f}  ({dt.datetime.fromtimestamp(start).astimezone()}),'
             f' {start - coarse:+.2f} s from coarse',
             f'R^2            {r2b:.4f}',
             f'slope          {slope:+.2f} deg per servo unit (mean of the two wheels)']
    if alt is not None:
        lines.append(f'runner-up      {alt[0] - coarse:+.1f} s from coarse, R^2 {alt[1]:.4f}'
                     f'  (margin {r2b - alt[1]:.4f})')
    print('\n'.join(lines))
    with open(os.path.join(args.out, 'sync.txt'), 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    with open(os.path.join(args.out, 'samples.csv'), 'w', newline='') as fh:
        wr = csv.writer(fh)
        wr.writerow(['video_t', 'wall', 'fl_deg', 'fr_deg', 'chassis_img_deg', 'servo_cmd'])
        for (t, a, b, c), x in zip(samples, cmd):
            wr.writerow([f'{t:.3f}', f'{start + t:.3f}', f'{a:+.3f}', f'{b:+.3f}',
                         f'{c:+.2f}', '' if np.isnan(x) else f'{x:.4f}'])

    # Pass 2: one full-resolution frame per step, mid-hold.
    fdir = os.path.join(args.out, 'frames')
    os.makedirs(fdir, exist_ok=True)
    end_wall = start + dur
    step_rows, map_rows = [], []
    for i, (step, wall, servo) in enumerate(rows):
        nxt = rows[i + 1][1] if i + 1 < len(rows) else end_wall
        hold = min(nxt, end_wall) - wall
        t_mid = wall + hold / 2 - start
        rec = {'step': step, 'servo': f'{servo:.4f}', 'wall': f'{wall:.3f}',
               'hold_s': f'{hold:.2f}', 'video_t': f'{t_mid:.3f}', 'photo': ''}
        sel = (start + tv >= wall + args.settle) & (start + tv < wall + hold - args.end_guard)
        rec['n'] = int(sel.sum())
        for name, arr in (('fl', fl), ('fr', fr)):
            v = arr[sel]
            rec[f'{name}_med'] = f'{np.median(v):+.3f}' if len(v) else ''
            rec[f'{name}_spread'] = f'{np.ptp(v):.3f}' if len(v) > 1 else ''
        if hold <= 0 or t_mid < 0 or t_mid > dur:
            print(f'step {step:3d}  servo {servo:.4f}: outside the video, skipped')
        else:
            name = f'step{step:03d}_{servo:.4f}.jpg'
            img = rotate(grab(args.video, t_mid), args.rotate)
            cv2.imwrite(os.path.join(fdir, name), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            rec['photo'] = name
            map_rows.append({'photo': name, 'servo': f'{servo:.4f}'})
            print(f'step {step:3d}  servo {servo:.4f}  t {t_mid:8.2f} s  hold {hold:6.1f} s  '
                  f'FL {rec["fl_med"]:>8} (+-{rec["fl_spread"] or "-"})  '
                  f'FR {rec["fr_med"]:>8} (+-{rec["fr_spread"] or "-"})')
        step_rows.append(rec)

    with open(os.path.join(args.out, 'steps.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=['step', 'servo', 'wall', 'hold_s', 'video_t',
                                            'photo', 'n', 'fl_med', 'fl_spread',
                                            'fr_med', 'fr_spread'])
        wr.writeheader()
        wr.writerows(step_rows)
    with open(os.path.join(args.out, 'frame_map.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=['photo', 'servo'])
        wr.writeheader()
        wr.writerows(map_rows)
    print(f'\n{len(map_rows)} frames -> {fdir}\nnext: python3 bench_photo_angles.py {fdir} '
          f'--map {os.path.join(args.out, "frame_map.csv")} --out angles.csv')


if __name__ == '__main__':
    main()
