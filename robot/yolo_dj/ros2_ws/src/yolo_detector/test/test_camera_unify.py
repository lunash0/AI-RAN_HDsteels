"""1091/1116 camera unification (2026-10-14): one working width, live intrinsics."""
import math

import numpy as np
import pytest

from yolo_detector import base_safety as S
from yolo_detector import lidar_follow as LF


def test_scale_intrinsics_identity_at_native_width():
    assert LF.scale_intrinsics(364.07, 333.24, 672, 672) == pytest.approx((364.07, 333.24))


def test_scale_intrinsics_1116_hd720_to_working_width():
    fx, cx = LF.scale_intrinsics(731.06, 654.91, 1280, S.WORK_WIDTH)
    assert fx == pytest.approx(731.06 * 672 / 1280)
    assert cx == pytest.approx(654.91 * 672 / 1280)


def test_bearing_same_at_native_and_working_resolution():
    # a person at the same physical spot: bbox scaled with the image
    x1, x2 = 900.0, 1000.0
    b_native = LF.bearing_from_bbox(x1, x2, 731.06, 654.91)
    s = S.WORK_WIDTH / 1280.0
    fx, cx = LF.scale_intrinsics(731.06, 654.91, 1280, S.WORK_WIDTH)
    b_work = LF.bearing_from_bbox(x1 * s, x2 * s, fx, cx)
    assert b_work == pytest.approx(b_native, abs=1e-9)
    assert abs(b_native) > math.radians(10)          # non-trivial case


cv2 = pytest.importorskip('cv2')
from yolo_detector.image_utils import downscale_to_width, shrink_jpeg  # noqa: E402


def _img(w, h):
    rng = np.random.default_rng(0)
    return rng.integers(0, 255, (h, w, 3), dtype=np.uint8)


def test_downscale_hd720_to_working_width():
    out = downscale_to_width(_img(1280, 720), S.WORK_WIDTH)
    assert out.shape == (378, 672, 3)


def test_downscale_passes_vga_through_untouched():
    img = _img(672, 376)
    assert downscale_to_width(img, S.WORK_WIDTH) is img


def test_shrink_jpeg_hd720():
    ok, enc = cv2.imencode('.jpg', _img(1280, 720))
    out = shrink_jpeg(enc.tobytes(), S.WORK_WIDTH, 85)
    dec = cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR)
    assert dec.shape[:2] == (378, 672)


def test_shrink_jpeg_vga_unchanged_bytes():
    ok, enc = cv2.imencode('.jpg', _img(672, 376))
    data = enc.tobytes()
    assert shrink_jpeg(data, S.WORK_WIDTH, 85) is data
