"""sensor_msgs/Image <-> numpy without cv_bridge (only the encodings used here)."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import CameraInfo, Image

_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}


def depth_to_numpy(msg: Image) -> np.ndarray:
    if msg.encoding != '32FC1':
        raise ValueError(f'expected 32FC1 depth, got {msg.encoding}')
    dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
    rows = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // 4)
    return rows[:, :msg.width].astype(np.float32)


def rgb_to_numpy(msg: Image) -> np.ndarray:
    """HxWx3 RGB (or HxW for mono8)."""
    channels = _CHANNELS.get(msg.encoding)
    if channels is None:
        raise ValueError(f'unsupported image encoding {msg.encoding}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if channels == 1:
        return pixels[..., 0]
    if msg.encoding.startswith('bgr'):
        return pixels[..., 2::-1]
    return pixels[..., :3]


def numpy_to_float_image(array: np.ndarray, header) -> Image:
    array = np.ascontiguousarray(array, dtype='<f4')
    msg = Image()
    msg.header = header
    msg.height, msg.width = array.shape
    msg.encoding = '32FC1'
    msg.is_bigendian = 0
    msg.step = msg.width * 4
    msg.data = array.tobytes()
    return msg


def downscale_camera_info(info: CameraInfo, factor: int, header) -> CameraInfo:
    """Intrinsics for ``image[::factor, ::factor]`` (pixel u' = u / factor)."""
    out = CameraInfo()
    out.header = header
    out.width = info.width // factor
    out.height = info.height // factor
    out.distortion_model = info.distortion_model
    out.d = list(info.d)
    k = list(info.k)
    for i in (0, 2, 4, 5):  # fx, cx, fy, cy
        k[i] /= factor
    out.k = k
    out.r = list(info.r)
    p = list(info.p)
    for i in (0, 2, 3, 5, 6, 7):  # fx, cx, Tx, fy, cy, Ty
        p[i] /= factor
    out.p = p
    return out
