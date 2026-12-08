"""Fixed-camera strip measurement in bench_photo_angles: synthetic strips with
known angles, cut by the frame edge and by zip-tie gaps."""

import math
import os
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bench_photo_angles as bpa  # noqa: E402

FLOOR = (188, 185, 180)
TAPE = (226, 147, 110)       # BGR of the 2026-12-05 tape where it is lit
TIE = (30, 30, 30)
BLUE = bpa.PRESETS['blue']


def rect(cx, cy, ang_deg, length, width):
    """Corners of a strip centred at (cx, cy), angle from image-up, CCW +."""
    a = math.radians(ang_deg)
    u = np.array([-math.sin(a), -math.cos(a)])
    n = np.array([-u[1], u[0]])
    c = np.array([cx, cy])
    return np.array([c + s * u * length / 2 + t * n * width / 2
                     for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def draw_strip(img, cx, cy, ang, length=900, width=70, ties=True, ss=4):
    """Anti-aliased strip (drawn at ss x and averaged) with two oblique ties."""
    h, w = img.shape[:2]
    big = cv2.resize(img, (w * ss, h * ss), interpolation=cv2.INTER_NEAREST)
    pts = rect(cx * ss, cy * ss, ang, length * ss, width * ss)
    cv2.fillPoly(big, [np.round(pts).astype(np.int32)], TAPE)
    if ties:
        for f in (-0.1, 0.15):
            a = math.radians(ang)
            u = np.array([-math.sin(a), -math.cos(a)])
            c = np.array([cx, cy]) + u * length * f
            tie = rect(c[0] * ss, c[1] * ss, ang + 65, 4 * width * ss, 18 * ss)
            cv2.fillPoly(big, [np.round(tie).astype(np.int32)], TIE)
    return cv2.resize(big, (w, h), interpolation=cv2.INTER_AREA)


@pytest.mark.parametrize('ang', [-24.0, -9.5, 0.0, 6.3, 17.0, 23.8])
def test_edge_fit_ignores_frame_cut_and_ties(ang):
    img = np.full((1000, 900, 3), FLOOR, np.uint8)
    # centre low so the strip runs well off the bottom edge
    img = draw_strip(img, 450, 820, ang)
    mask, _ = bpa.roi_mask(img, (0, 0, 1, 1), BLUE)
    got, length, width, rms, nseg = bpa.edge_axis(mask)
    assert nseg >= 2, 'the ties should cut the strip'
    assert got == pytest.approx(ang, abs=0.05)
    assert width == pytest.approx(70, abs=2)
    assert rms < 1.0


def test_principal_axis_is_biased_by_the_cut_and_edge_fit_is_not():
    """The reason edge_axis exists: an oblique end cut tilts the pixel axis."""
    ang = 20.0
    img = np.full((1000, 900, 3), FLOOR, np.uint8)
    img = draw_strip(img, 450, 900, ang, length=700, width=120, ties=False)
    mask, _ = bpa.roi_mask(img, (0, 0, 1, 1), BLUE)
    ys, xs = np.nonzero(mask)
    pca = bpa.strip_axis(ys, xs)[0]
    edge = bpa.edge_axis(mask)[0]
    assert abs(edge - ang) < 0.05
    assert abs(pca - ang) > 4 * abs(edge - ang)


def test_measure_fixed_reports_each_wheel_against_image_up():
    img = np.full((1080, 1920, 3), FLOOR, np.uint8)
    img = draw_strip(img, 700, 900, 12.0)     # left wheel, front toward the left
    img = draw_strip(img, 1250, 900, -7.0)    # right wheel, front toward the right
    img = draw_strip(img, 960, 120, 0.4, length=300, ties=False)  # reference
    args = SimpleNamespace(roi_left=(0.2, 0.35, 0.5, 1.0), roi_right=(0.5, 0.35, 0.85, 1.0),
                           roi_ref=(0.4, 0.0, 0.6, 0.3), debug_dir=None)
    m = bpa.measure_fixed(img, BLUE, args)
    assert m['left_deg'] == pytest.approx(12.0, abs=0.05)
    assert m['right_deg'] == pytest.approx(-7.0, abs=0.05)
    # A binary mask puts a near-vertical edge on a pixel staircase with only a
    # couple of steps, so a short strip reads up to ~0.1 deg off near 0 deg
    # (measured: 270 px visible, max 0.10; 430 px, 0.07; 630 px, 0.045).
    assert m['chassis_img_deg'] == pytest.approx(0.4, abs=0.15)
    # dispatch: measure_bgr takes the fixed path when both regions are set
    m2 = bpa.measure_bgr(img, BLUE, args)
    assert m2['left_deg'] == m['left_deg']


def test_empty_region_is_an_error_naming_the_wheel():
    img = np.full((600, 800, 3), FLOOR, np.uint8)
    img = draw_strip(img, 200, 400, 5.0)
    args = SimpleNamespace(roi_left=(0.0, 0.0, 0.5, 1.0), roi_right=(0.6, 0.0, 1.0, 1.0),
                           roi_ref=None, debug_dir=None)
    with pytest.raises(ValueError, match='right strip'):
        bpa.measure_fixed(img, BLUE, args)


def test_parse_roi_rejects_bad_boxes():
    assert bpa.parse_roi('0.1,0.2,0.5,1') == (0.1, 0.2, 0.5, 1.0)
    for bad in ('0.5,0.2,0.1,1', '0,0,1', '0,0,1.2,1'):
        with pytest.raises(Exception):
            bpa.parse_roi(bad)
