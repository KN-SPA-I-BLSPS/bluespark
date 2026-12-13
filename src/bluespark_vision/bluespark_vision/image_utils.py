"""Convert between OpenCV frames and sensor_msgs/Image.

Inside BlueSpark a frame is always what OpenCV uses: a uint8 numpy array of
shape (height, width, 3), values 0-255, channels in BGR order. YOLO
(ultralytics) expects exactly this when it gets a numpy array.

Frames from other sources can arrive in another order: Gazebo publishes
`rgb8`, for example. `ros_image_to_cv2` reads the message's `encoding` and
always returns BGR, so the vision code works the same for every camera.
"""

import numpy as np
from sensor_msgs.msg import Image

# encoding -> (channels, index of the B, G, R channels in a pixel)
_COLOR_ENCODINGS = {
    'bgr8': (3, (0, 1, 2)),
    'rgb8': (3, (2, 1, 0)),
    'bgra8': (4, (0, 1, 2)),
    'rgba8': (4, (2, 1, 0)),
}


def cv2_to_ros_image(frame, frame_id='camera_link', stamp=None) -> Image:
    """Pack an OpenCV frame (BGR, or one-channel grayscale) into an Image."""
    frame = np.ascontiguousarray(frame, dtype=np.uint8)
    if frame.ndim == 2:
        encoding, channels = 'mono8', 1
    elif frame.ndim == 3 and frame.shape[2] == 3:
        encoding, channels = 'bgr8', 3
    else:
        raise ValueError(
            f'Expected a BGR or grayscale frame, got shape {frame.shape}')

    msg = Image()
    if stamp:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = frame.shape[0]
    msg.width = frame.shape[1]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = frame.shape[1] * channels  # bytes per row
    msg.data = frame.tobytes()
    return msg


def ros_image_to_cv2(msg: Image) -> np.ndarray:
    """Unpack an Image into an OpenCV frame: uint8, (height, width, 3), BGR."""
    encoding = msg.encoding.lower()
    if encoding in _COLOR_ENCODINGS:
        channels, bgr = _COLOR_ENCODINGS[encoding]
    elif encoding == 'mono8':
        channels, bgr = 1, None
    else:
        raise ValueError(
            f"Unsupported image encoding '{msg.encoding}' "
            f"(supported: {', '.join(sorted(_COLOR_ENCODINGS))}, mono8)")

    # A row can be longer than width * channels (padding at the end), so cut
    # rows by `step` and drop the padding.
    row_bytes = msg.width * channels
    step = msg.step or row_bytes
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, step)
    pixels = rows[:, :row_bytes].reshape(msg.height, msg.width, channels)

    if bgr is None:  # grayscale: the detector needs three channels
        return np.repeat(pixels, 3, axis=2)
    if bgr == (0, 1, 2) and channels == 3:
        # Already BGR. No copy unless rows had padding (OpenCV needs
        # contiguous memory).
        return np.ascontiguousarray(pixels)
    return np.ascontiguousarray(pixels[:, :, list(bgr)])
