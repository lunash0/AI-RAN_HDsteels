#!/usr/bin/env python3
"""sensor_msgs/Image <-> numpy, without cv_bridge.

Why not cv_bridge?
------------------
This container has two Python interpreters:

    /usr/bin/python3   numpy 1.26.4, cv2 4.6.0, working cv_bridge,
                       but NO torch / ultralytics
    /opt/venv/bin/py3  numpy 2.4.3, torch 2.7.0, ultralytics, cv2 5.0.0

We must run under the venv, because that is where torch and YOLO live.  But
cv_bridge ships a compiled boost extension (cv_bridge_boost) that was built
against NumPy 1.x, so under NumPy 2.4.3 it fails:

    ImportError: A module that was compiled using NumPy 1.x cannot be run in
                 NumPy 2.4.3
    KeyError: 16          <- from cv_bridge.cv2_to_imgmsg()

The alternatives were:
  (a) downgrade the venv to numpy<2  -- rejected: torch 2.7.0 is the one thing
      GOAL.md/CLAUDE.md explicitly forbid disturbing, and numpy is exactly the
      kind of dependency that drags torch with it.
  (b) install torch into the system interpreter -- rejected: multi-GB, needs
      the internet, and duplicates the CUDA stack.
  (c) stop using cv_bridge.  <- chosen.

sensor_msgs/Image is just a header plus a flat byte buffer, so the conversion
is a reshape.  Dropping cv_bridge removes the only ABI-coupled component and
makes the node work under the venv interpreter with no downgrades at all.
"""

import numpy as np
from sensor_msgs.msg import Image

# encoding -> channel count
_CHANNELS = {
    'mono8': 1, '8uc1': 1,
    'bgr8': 3, 'rgb8': 3, '8uc3': 3,
    'bgra8': 4, 'rgba8': 4, '8uc4': 4,
}


def imgmsg_to_bgr(msg: Image) -> np.ndarray:
    """Convert a sensor_msgs/Image into an HxWx3 BGR uint8 array.

    Handles the encodings the AI Worker's cameras actually emit.  The ZED
    wrapper publishes bgra8 on rgb/image_rect_color, RealSense publishes rgb8,
    so both paths matter.
    """
    enc = msg.encoding.lower()
    if enc not in _CHANNELS:
        raise ValueError(
            f'unsupported image encoding {msg.encoding!r}; '
            f'supported: {sorted(_CHANNELS)}')
    ch = _CHANNELS[enc]

    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    step = msg.step if msg.step else msg.width * ch
    need = msg.height * step
    if buf.size < need:
        raise ValueError(
            f'image buffer too small: got {buf.size}, need {need} '
            f'({msg.height}x{msg.width}x{ch}, step={step})')

    # Respect `step`: rows may be padded.
    rows = buf[:need].reshape(msg.height, step)
    arr = rows[:, :msg.width * ch].reshape(msg.height, msg.width, ch)

    if enc in ('mono8', '8uc1'):
        return np.repeat(arr, 3, axis=2).copy()
    if enc == 'rgb8':
        return arr[:, :, ::-1].copy()             # RGB -> BGR
    if enc == 'rgba8':
        return arr[:, :, [2, 1, 0]].copy()        # RGBA -> BGR
    if enc == 'bgra8':
        return arr[:, :, :3].copy()               # BGRA -> BGR
    return arr.copy()                             # bgr8 / 8UC3


def bgr_to_imgmsg(bgr: np.ndarray, frame_id: str = '') -> Image:
    """Convert an HxWx3 BGR uint8 array into a sensor_msgs/Image (bgr8)."""
    if bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError(f'expected HxWx3 BGR array, got shape {bgr.shape}')
    arr = np.ascontiguousarray(bgr, dtype=np.uint8)
    msg = Image()
    msg.height, msg.width = int(arr.shape[0]), int(arr.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = arr.tobytes()
    msg.header.frame_id = frame_id
    return msg


def downscale_to_width(bgr: np.ndarray, width: int) -> np.ndarray:
    """Resize to `width` keeping aspect; frames already that narrow pass through.

    1091 vs 1116 (2026-10-14): the robots publish different ZED resolutions and
    their driver settings are not ours to change, so the scanner brings every
    frame to one working width here instead.
    """
    w = bgr.shape[1]
    if w <= width:
        return bgr
    import cv2
    h = int(round(bgr.shape[0] * width / w))
    return cv2.resize(bgr, (width, h), interpolation=cv2.INTER_LINEAR)


def shrink_jpeg(data: bytes, width: int, quality: int = 85) -> bytes:
    """JPEG bytes -> JPEG bytes no wider than `width` (server path).

    Measured on the 1116 Orin: 1280x720 -> 672x378 decode+resize+encode
    ~12-15 ms, payload ~3.5x smaller, which the 5G uplink pays back. Frames
    already narrow enough are returned untouched (1091: no extra work).
    """
    import cv2
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError('undecodable JPEG')
    if img.shape[1] <= width:
        return data
    small = downscale_to_width(img, width)
    ok, enc = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError('JPEG encode failed')
    return enc.tobytes()
