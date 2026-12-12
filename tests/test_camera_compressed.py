"""CameraComponent's `compressed` port (PEP 0008): the driver's own encoded frame, sent once per new frame.

WHY (Zach, 2026-12-11: "we're expecting it to be able to show the state and achieve Foxglove level latency"): a UVC
camera's MJPEG frame goes out as the camera sent it; the decoded Image stays on `current_state` for other readers.
"""

from __future__ import annotations

import os

import numpy as np

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

from robot_msgs.sensor import CompressedImage, Image  # noqa: E402
from robot_msgs.std import Header  # noqa: E402

import robot_components as rc  # noqa: E402
from robot_drivers import IdealCamera  # noqa: E402


class JpegCamera(IdealCamera):
    """IdealCamera plus `compressed()`: the frame a test hands it, the same object until it is replaced."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.frame: CompressedImage | None = None

    def compressed(self) -> CompressedImage | None:
        return self.frame


def jpeg(stamp: float) -> CompressedImage:
    return CompressedImage(data=np.array([0xFF, 0xD8, 1, 2, 3, 0xFF, 0xD9], np.uint8), header=Header(stamp, "cam"))


def test_the_port_is_typed_sensor_compressed_image():
    assert rc.CameraComponent._lk_ports["compressed"].output
    assert rc.CameraComponent._lk_ports["compressed"].type in ("sensor/CompressedImage", CompressedImage)


def test_a_new_frame_is_sent_once_and_current_state_stays_the_image():
    driver = JpegCamera("front", "rgb")
    camera = rc.CameraComponent(driver=driver)
    assert camera.update().compressed is None  # no frame yet: nothing sent
    driver.frame = jpeg(100.0)
    out = camera.update()
    assert out.compressed is driver.frame and out.compressed.tobytes()[:2] == b"\xff\xd8"
    assert isinstance(out.current_state, Image)
    assert camera.update().compressed is None  # the same frame again: not sent twice
    driver.frame = jpeg(100.0)  # another object, same capture stamp: the same frame
    assert camera.update().compressed is None
    driver.frame = jpeg(100.04)
    assert camera.update().compressed is driver.frame


def test_a_driver_without_compressed_leaves_the_port_silent():
    camera = rc.CameraComponent(driver=IdealCamera("front", "rgb"))
    for _ in range(3):
        out = camera.update()
        assert out.compressed is None and isinstance(out.current_state, Image)


def test_a_failing_compressed_is_logged_not_raised():
    class Broken(JpegCamera):
        def compressed(self):
            raise RuntimeError("stream gone")

    out = rc.CameraComponent(driver=Broken("front", "rgb")).update()
    assert out.compressed is None and isinstance(out.current_state, Image)
