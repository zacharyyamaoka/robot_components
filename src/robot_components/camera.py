"""`CameraComponent` and `RgbdCameraComponent`: one camera on the standard part ports, any `CameraDriver` inside.

    from robot_components import RgbdCameraComponent
    from robot_models.interfaces import GenericCamera

    camera = RgbdCameraComponent(driver=GenericCamera("front", kind="rgbd"))   # driver_realsense's part the same
    with lk.System("cell") as cell:
        camera_out = camera(set_config=tuner.settings)
        detector(image=camera_out.current_state, depth=camera_out.depth)

`current_state` is the colour Image (an RGBD driver's colour too); the RGBD component adds `depth`, so every camera's
`current_state` is one port type. `camera_info` (the optics) publishes when it may have changed: the first step, after a
set_config, a utility or a get_config. A camera has no `set_state`: a sensor's state is read, never set.

WHY no gimbal here: a PTZ camera's pan and tilt are joints, not optics; a gimbal is a servo-type component beside this
one when it is needed (the OBSBOT's twin drives them through JOINT_MODEL).
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out

from robot_components.diagnostics import CameraDiagnostics, RgbdCameraDiagnostics
from robot_components.driver_protocols import CameraDriver
from robot_components.part import PartComponent


class CameraComponent(PartComponent):
    """One camera on ports, any CameraDriver inside, colour only."""

    protocol = CameraDriver
    needs_depth = False

    @dataclasses.dataclass(frozen=True)
    class Config(PartComponent.Config):
        dx: CameraDiagnostics = CameraDiagnostics()

    @dataclasses.dataclass
    class State(PartComponent.State):
        depth: Any = None  # the last depth Image (an RGBD driver's)
        camera_info: Any = None  # the optics, as last read

    set_config = In("sensor/CameraSettings", optional=True, fresh=True)
    current_state = Out("sensor/Image")
    current_config = Out("sensor/CameraSettings")
    camera_info = Out("sensor/CameraInfo")

    def activate(self) -> None:
        super().activate()
        if self.needs_depth and self.driver.kind != "rgbd":
            raise TypeError(f"{type(self).__name__}(driver={type(self.driver).__name__}): the driver's kind is "
                            f"{self.driver.kind!r}, not 'rgbd'. Fix: CameraComponent(driver=...) for a colour camera")

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        info = None
        if changed or "current_config" in publish or self.state.camera_info is None:
            info, _ = self._call("camera_info", self.driver.camera_info, refusal=False)
            if info is not None:
                self.state.camera_info = info
        from robot_msgs.sensor import RgbdFrame

        image, depth = (reading.color, reading.depth) if isinstance(reading, RgbdFrame) else (reading, None)
        self.state.reading = reading
        if image is not None:
            self.state.current_state, self.state.depth = image, depth
        self._unchanged(float(image.header.stamp) if image is not None else None)
        return {"current_state": image, "depth": depth, "camera_info": info}

    def dx_sources(self) -> dict[str, Any]:
        """A camera's spec reads this step's colour `image` and `depth` (an RGBD frame split), and `unchanged_steps`."""
        reading = self.state.reading
        from robot_msgs.sensor import RgbdFrame

        image, depth = (reading.color, reading.depth) if isinstance(reading, RgbdFrame) else (reading, None)
        return {"image": image, "depth": depth, "unchanged_steps": self.state.unchanged_steps}


class RgbdCameraComponent(CameraComponent):
    """A CameraComponent with a `depth` port: an RGBD driver's frame, split into its colour `current_state` and its
    `depth` (both robot_msgs Images). A driver whose `kind` is not "rgbd" is refused at activate."""

    needs_depth = True

    @dataclasses.dataclass(frozen=True)
    class Config(CameraComponent.Config):
        dx: RgbdCameraDiagnostics = RgbdCameraDiagnostics()

    depth = Out("sensor/Image")


__all__ = ["CameraComponent", "RgbdCameraComponent"]
