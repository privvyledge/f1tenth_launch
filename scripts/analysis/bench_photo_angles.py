#!/usr/bin/env python3
"""Measure front-wheel angles from overhead bench-sweep photos.

Each photo shows the car from directly above, **front of the car toward the
top of the frame**, with three strips of the same coloured tape in view:

    left front wheel   a strip along the light ruler taped to that wheel
    chassis            a strip along a ruler taped flat to the top plate
    right front wheel  a strip along the ruler taped to that wheel

The strips are found by colour, assigned left / middle / right by their
horizontal position, and each one's direction is the principal axis of its
pixels. A wheel's angle is reported relative to the chassis strip, so the
phone does not have to be held square to the car: only level.

Neither ruler has to be aligned with its wheel. A constant per-wheel mounting
offset cancels in the servo->angle slope, the travel limits and the left/right
asymmetry, which is everything this sweep is for. What matters is that the
rulers are rigid and are not touched during the sweep; the repeated centre
photos measure exactly that.

Angles are in degrees, positive = the wheel's front points to the car's LEFT
(REP-103), as seen from above.

Photos are paired with servo values either from the --log CSV that
``bench_servo_sweep.py --log`` writes (one row per step, in order; one photo
per step) or from an explicit --map CSV with columns ``photo,servo``.

Usage:
    python3 bench_photo_angles.py PHOTO_DIR --log sweep_log.csv \
        --out angles.csv --debug-dir overlays/
    python3 bench_photo_angles.py PHOTO_DIR --map photo_servo.csv --out angles.csv
    python3 bench_photo_angles.py PHOTO_DIR --tune     # colour mask check only

Then: python3 reduce_bench_sweep.py --angles angles.csv
"""

import argparse
import csv
import math
import os
import sys

import cv2
import numpy as np

# HSV ranges (OpenCV: H 0-179, S/V 0-255). Painter's tapes are saturated; the
# floor, the chassis and the tyres are not, so saturation does most of the work.
PRESETS = {
    'blue':   [((95, 90, 50), (130, 255, 255))],
    'green':  [((40, 70, 50), (85, 255, 255))],
    'orange': [((5, 120, 90), (22, 255, 255))],
    'pink':   [((145, 70, 80), (179, 255, 255)), ((0, 70, 80), (4, 255, 255))],
    'yellow': [((22, 90, 90), (36, 255, 255))],
}

IMAGE_EXT = ('.jpg', '.jpeg', '.png')


def list_photos(photo_dir):
    names = [n for n in os.listdir(photo_dir) if n.lower().endswith(IMAGE_EXT)]
    if not names:
        heic = [n for n in os.listdir(photo_dir) if n.lower().endswith('.heic')]
        if heic:
            sys.exit(f'{len(heic)} .HEIC photos and no JPEGs: set the phone camera to '
                     '"Most Compatible" (JPEG) or convert them first')
        sys.exit(f'no photos in {photo_dir}')
    keys = {n: exif_time(os.path.join(photo_dir, n)) for n in names}
    order = sorted(names, key=lambda n: (keys[n] or ('', ''), n))
    # Capture order decides the pairing with the log, so say when it rests on
    # file names: phone counters wrap (IMG_9999 -> IMG_0001), and a tie inside
    # one EXIF second falls back to the name.
    no_time = [n for n in names if keys[n] is None]
    if no_time:
        print(f'WARNING: {len(no_time)} photos carry no EXIF time and are ordered by file '
              f'name: {", ".join(sorted(no_time)[:5])}', file=sys.stderr)
    ties = [(a, b) for a, b in zip(order, order[1:]) if keys[a] and keys[a] == keys[b]]
    if ties:
        print(f'WARNING: {len(ties)} photo pairs share an EXIF time and are ordered by file '
              f'name, e.g. {ties[0][0]} / {ties[0][1]}; check the order printed below',
              file=sys.stderr)
    return order


def exif_time(path):
    """(DateTimeOriginal, sub-second digits) as sortable strings, or None."""
    try:
        from PIL import Image
        with Image.open(path) as im:
            exif = im.getexif()
            # 0x9003 DateTimeOriginal and 0x9291 SubSecTimeOriginal live in the
            # Exif sub-IFD; 0x0132 DateTime and 0x9290 SubSecTime are fallbacks.
            sub = exif.get_ifd(0x8769) if hasattr(exif, 'get_ifd') else {}
            t = sub.get(0x9003) or exif.get(0x0132)
            if not t:
                return None
            frac = str(sub.get(0x9291) or sub.get(0x9290) or '').strip()
            return t, frac.ljust(6, '0')
    except Exception:
        return None


def colour_mask(bgr, ranges, max_side):
    scale = 1.0
    h, w = bgr.shape[:2]
    if max(h, w) > max_side:
        scale = max_side / max(h, w)
        bgr = cv2.resize(bgr, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return bgr, mask, scale


def strip_axis(ys, xs):
    """Principal axis of a pixel cloud: (angle_deg, length_px, width_px, cx, cy).

    angle is measured from image-up, counter-clockwise positive, folded into
    (-90, 90]: a strip has no head or tail.
    """
    pts = np.column_stack([xs, ys]).astype(np.float64)
    c = pts.mean(axis=0)
    d = pts - c
    cov = d.T @ d / len(d)
    evals, evecs = np.linalg.eigh(cov)
    major = evecs[:, 1]
    # image y grows downward; up = (0, -1). CCW-from-above is CCW in the image.
    ang = math.degrees(math.atan2(-major[0], -major[1]))
    if ang > 90:
        ang -= 180
    elif ang <= -90:
        ang += 180
    # length/width of a uniform rectangle from its variances: L = sqrt(12 var)
    length = math.sqrt(12 * max(evals[1], 0))
    width = math.sqrt(12 * max(evals[0], 0))
    return ang, length, width, c[0], c[1]


def find_strips(mask, min_aspect, min_len_frac):
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    h, w = mask.shape
    cands = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < 200:
            continue
        ys, xs = np.nonzero(labels == i)
        ang, length, width, cx, cy = strip_axis(ys, xs)
        if width <= 0 or length / max(width, 1e-6) < min_aspect:
            continue
        if length < min_len_frac * max(h, w):
            continue
        cands.append({'angle': ang, 'length': length, 'width': width,
                      'cx': cx, 'cy': cy, 'area': len(xs), 'label': i})
    cands.sort(key=lambda s: s['area'], reverse=True)
    return cands[:3], labels


def measure(path, ranges, args):
    bgr = cv2.imread(path)
    if bgr is None:
        raise ValueError('unreadable image')
    return measure_bgr(bgr, ranges, args, os.path.basename(path))


def measure_bgr(bgr, ranges, args, debug_name=None):
    """measure() on an image already in memory; debug_name names its overlay."""
    small, mask, scale = colour_mask(bgr, ranges, args.max_side)
    strips, labels = find_strips(mask, args.min_aspect, args.min_len_frac)
    if len(strips) < 3:
        raise ValueError(f'found {len(strips)} tape strips, need 3 '
                         f'(try --tune, another --colour, or better light)')
    strips.sort(key=lambda s: s['cx'])
    left, chassis, right = strips
    # Car front is toward the top of the frame, so a wheel strip pointing well
    # off vertical means the frame is rotated or a strip was misassigned.
    if abs(chassis['angle']) > args.max_frame_rot:
        raise ValueError(f'chassis strip is {chassis["angle"]:+.1f} deg from image-up; '
                         f'hold the phone with the car front toward the top')
    out = {
        'left_deg': left['angle'] - chassis['angle'],
        'right_deg': right['angle'] - chassis['angle'],
        'chassis_img_deg': chassis['angle'],
        # The chassis strip sits behind the front wheels, so with the front at the
        # top it is lower in the frame. False means the picture is upside down,
        # which swaps the wheel labels and is otherwise invisible.
        'chassis_behind': chassis['cy'] > max(left['cy'], right['cy']),
        'len_px': ' '.join(f'{s["length"] / scale:.0f}' for s in (left, chassis, right)),
        'aspect': ' '.join(f'{s["length"] / s["width"]:.1f}' for s in (left, chassis, right)),
    }
    if args.debug_dir and debug_name:
        draw_overlay(small, labels, (left, chassis, right), out,
                     os.path.join(args.debug_dir, debug_name))
    return out


def draw_overlay(img, labels, strips, out, dst):
    vis = img.copy()
    colours = ((0, 0, 255), (0, 255, 255), (255, 0, 0))
    for s, col, name in zip(strips, colours, ('L', 'C', 'R')):
        vis[labels == s['label']] = (0.5 * vis[labels == s['label']] + 0.5 * np.array(col)).astype(np.uint8)
        a = math.radians(s['angle'])
        dx, dy = -math.sin(a), -math.cos(a)
        half = s['length'] / 2
        p0 = (int(s['cx'] - dx * half), int(s['cy'] - dy * half))
        p1 = (int(s['cx'] + dx * half), int(s['cy'] + dy * half))
        cv2.line(vis, p0, p1, col, 2)
        cv2.putText(vis, f'{name} {s["angle"]:+.2f}', (int(s['cx']) + 8, int(s['cy'])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.putText(vis, f'L {out["left_deg"]:+.2f}  R {out["right_deg"]:+.2f} deg vs chassis',
                (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(dst, vis)


def servo_values(args, photos):
    if args.map:
        with open(args.map) as fh:
            m = {r['photo'].strip(): float(r['servo']) for r in csv.DictReader(fh)}
        missing = [p for p in photos if p not in m]
        if missing:
            sys.exit(f'--map has no servo for: {", ".join(missing)}')
        return [m[p] for p in photos]
    with open(args.log) as fh:
        steps = [float(r['servo']) for r in csv.DictReader(fh)]
    if len(steps) != len(photos):
        print(f'{len(photos)} photos but {len(steps)} logged steps -- they must pair '
              f'one-to-one. Write a --map CSV (photo,servo) instead. In capture order:',
              file=sys.stderr)
        for i in range(max(len(steps), len(photos))):
            p = photos[i] if i < len(photos) else '-'
            s = f'{steps[i]:.4f}' if i < len(steps) else '-'
            print(f'  {i:3d}  {p:24s}  {s}', file=sys.stderr)
        sys.exit(1)
    return steps


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('photo_dir')
    src = ap.add_mutually_exclusive_group()
    src.add_argument('--log', help='bench_servo_sweep.py --log CSV (one row per step)')
    src.add_argument('--map', help='CSV with columns photo,servo')
    ap.add_argument('--out', default='angles.csv')
    ap.add_argument('--colour', default='blue', choices=sorted(PRESETS))
    ap.add_argument('--hsv', nargs=6, type=int, metavar=('HLO', 'SLO', 'VLO', 'HHI', 'SHI', 'VHI'),
                    help='custom HSV range instead of --colour')
    ap.add_argument('--debug-dir', help='write an overlay image per photo here')
    ap.add_argument('--tune', action='store_true',
                    help='write the colour mask of each photo to --debug-dir and stop')
    ap.add_argument('--max-side', type=int, default=2400,
                    help='downscale photos to this many pixels on the long side')
    ap.add_argument('--min-aspect', type=float, default=5.0)
    ap.add_argument('--min-len-frac', type=float, default=0.06,
                    help='shortest strip, as a fraction of the long image side')
    ap.add_argument('--max-frame-rot', type=float, default=30.0)
    args = ap.parse_args()

    ranges = ([(tuple(args.hsv[:3]), tuple(args.hsv[3:]))] if args.hsv
              else PRESETS[args.colour])
    if args.debug_dir:
        os.makedirs(args.debug_dir, exist_ok=True)
    photos = list_photos(args.photo_dir)

    if args.tune:
        if not args.debug_dir:
            sys.exit('--tune needs --debug-dir')
        for p in photos:
            _, mask, _ = colour_mask(cv2.imread(os.path.join(args.photo_dir, p)),
                                     ranges, args.max_side)
            strips, _ = find_strips(mask, args.min_aspect, args.min_len_frac)
            cv2.imwrite(os.path.join(args.debug_dir, 'mask_' + p), mask)
            print(f'{p}: {len(strips)} strip candidates')
        return

    if not (args.log or args.map):
        sys.exit('pass --log or --map to pair photos with servo values')
    servos = servo_values(args, photos)

    rows, failed = [], 0
    for p, s in zip(photos, servos):
        try:
            m = measure(os.path.join(args.photo_dir, p), ranges, args)
        except ValueError as e:
            print(f'{p}  servo {s:.4f}: FAILED -- {e}', file=sys.stderr)
            failed += 1
            continue
        rows.append({'photo': p, 'servo': f'{s:.4f}',
                     'fl_deg': f'{m["left_deg"]:+.3f}', 'fr_deg': f'{m["right_deg"]:+.3f}',
                     'chassis_img_deg': f'{m["chassis_img_deg"]:+.3f}',
                     'len_px': m['len_px'], 'aspect': m['aspect']})
        print(f'{p}  servo {s:.4f}  FL {m["left_deg"]:+7.2f}  FR {m["right_deg"]:+7.2f}  '
              f'(frame {m["chassis_img_deg"]:+.1f})')
        if not m['chassis_behind']:
            print(f'{p}: WARNING chassis strip is above the wheels -- photo upside down? '
                  'Wheel labels would be swapped', file=sys.stderr)

    with open(args.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=['photo', 'servo', 'fl_deg', 'fr_deg',
                                           'chassis_img_deg', 'len_px', 'aspect'])
        w.writeheader()
        w.writerows(rows)
    print(f'\n{len(rows)} photos measured, {failed} failed -> {args.out}')
    if failed:
        sys.exit(2)


if __name__ == '__main__':
    main()
