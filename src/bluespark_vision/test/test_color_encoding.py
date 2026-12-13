"""Colors must come out right for every camera source (issue #12).

Every test uses the same picture: a red, a green and a blue stripe. After any
path through the code the frame must be BGR (what OpenCV and YOLO use): the
red stripe is (0, 0, 255), green (0, 255, 0) and blue (255, 0, 0). One
picture with three different colors catches any swap of channels.

Run: python3 -m pytest src/bluespark_vision/test/test_color_encoding.py
"""

from bluespark_vision import camera
from bluespark_vision.image_utils import cv2_to_ros_image, ros_image_to_cv2
import numpy as np
import pytest
from sensor_msgs.msg import Image

H, W = 6, 9  # three stripes, 3 px wide each
RED, GREEN, BLUE = (255, 0, 0), (0, 255, 0), (0, 0, 255)  # as R, G, B


def stripes_rgb():
    """Return the test picture as R, G, B values, shape (H, W, 3)."""
    frame = np.zeros((H, W, 3), dtype=np.uint8)
    frame[:, 0:3] = RED
    frame[:, 3:6] = GREEN
    frame[:, 6:9] = BLUE
    return frame


def stripes_bgr():
    return stripes_rgb()[:, :, ::-1].copy()


def assert_bgr_stripes(frame):
    assert frame.dtype == np.uint8
    assert frame.shape == (H, W, 3)
    assert tuple(frame[0, 1]) == (0, 0, 255), 'red stripe is not red'
    assert tuple(frame[0, 4]) == (0, 255, 0), 'green stripe is not green'
    assert tuple(frame[0, 7]) == (255, 0, 0), 'blue stripe is not blue'
    np.testing.assert_array_equal(frame, stripes_bgr())


def image_msg(pixels, encoding, padding=0):
    """Build a sensor_msgs/Image like another node (Gazebo bridge) sends it."""
    height, width = pixels.shape[:2]
    rows = pixels.reshape(height, -1)
    if padding:
        rows = np.hstack([rows, np.full((height, padding), 7, np.uint8)])
    msg = Image()
    msg.height, msg.width = height, width
    msg.encoding = encoding
    msg.step = rows.shape[1]
    msg.data = rows.tobytes()
    return msg


# --- receiving side: vision_node (ros_image_to_cv2) ---------------------------

def test_camera_node_to_vision_node_keeps_colors():
    """USB / TCP / CSI: camera_node publishes BGR, vision_node reads it."""
    msg = cv2_to_ros_image(stripes_bgr())
    assert msg.encoding == 'bgr8'
    assert msg.step == W * 3
    assert_bgr_stripes(ros_image_to_cv2(msg))


def test_rgb8_from_gazebo_is_converted_to_bgr():
    """ros_gz_bridge publishes Gazebo cameras as rgb8."""
    assert_bgr_stripes(ros_image_to_cv2(image_msg(stripes_rgb(), 'rgb8')))


@pytest.mark.parametrize('encoding, order', [
    ('rgba8', [0, 1, 2]), ('bgra8', [2, 1, 0])])
def test_four_channel_encodings(encoding, order):
    rgb = stripes_rgb()
    pixels = np.dstack([rgb[:, :, order], np.full((H, W), 255, np.uint8)])
    assert_bgr_stripes(ros_image_to_cv2(image_msg(pixels, encoding)))


def test_rows_with_padding():
    """A row can have extra bytes at the end (step > width * channels)."""
    msg = image_msg(stripes_rgb(), 'rgb8', padding=5)
    assert_bgr_stripes(ros_image_to_cv2(msg))
    msg = image_msg(stripes_bgr(), 'bgr8', padding=5)
    assert_bgr_stripes(ros_image_to_cv2(msg))


def test_mono8_becomes_three_channels():
    gray = np.arange(H * W, dtype=np.uint8).reshape(H, W)
    frame = ros_image_to_cv2(cv2_to_ros_image(gray))
    assert frame.shape == (H, W, 3)
    for c in range(3):
        np.testing.assert_array_equal(frame[:, :, c], gray)


def test_unknown_encoding_is_an_error_not_wrong_colors():
    msg = image_msg(stripes_rgb(), 'yuv422')
    with pytest.raises(ValueError, match='yuv422'):
        ros_image_to_cv2(msg)


def test_values_stay_uint8_0_255():
    frame = ros_image_to_cv2(image_msg(stripes_rgb(), 'rgb8'))
    assert frame.dtype == np.uint8 and frame.max() == 255


# --- sending side: UniversalCamera.read() --------------------------------------

class FakePicamera2:
    """Returns frames the way picamera2 does for format "XBGR8888".

    picamera2 maps "XBGR8888" to "RGBX" (FORMAT_TABLE and mode_lookup in
    picamera2/request.py): every pixel is [R, G, B, 255] in memory.
    """

    def capture_array(self):
        rgb = stripes_rgb()
        return np.dstack([rgb, np.full((H, W), 255, np.uint8)])


def make_camera(rpi_cam=None, latest_frame=None):
    cam = camera.UniversalCamera.__new__(camera.UniversalCamera)  # no hardware
    cam.rpi_cam = rpi_cam
    cam.cv_cam = None
    if latest_frame is not None:
        import threading
        cam.cv_cam = object()
        cam.lock = threading.Lock()
        cam.latest_frame = latest_frame
    return cam


def test_csi_camera_picamera2_gives_bgr():
    ok, frame = make_camera(rpi_cam=FakePicamera2()).read()
    assert ok
    assert_bgr_stripes(frame)


def test_usb_and_tcp_frames_are_passed_through():
    """cv2.VideoCapture (USB, MJPEG over TCP) already gives BGR."""
    ok, frame = make_camera(latest_frame=stripes_bgr()).read()
    assert ok
    assert_bgr_stripes(frame)


def test_csi_camera_whole_chain():
    """picamera2 -> camera_node -> topic -> vision_node."""
    ok, frame = make_camera(rpi_cam=FakePicamera2()).read()
    assert ok
    assert_bgr_stripes(ros_image_to_cv2(cv2_to_ros_image(frame)))
