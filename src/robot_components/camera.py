"""`CameraComponent`, `RgbdCameraComponent` and `HyperspectralCameraComponent`: one camera on the standard part ports, any
`CameraDriver` inside.

    from robot_components import RgbdCameraComponent
    from robot_models.interfaces import GenericCamera

    camera = RgbdCameraComponent(driver=GenericCamera("front", kind="rgbd"))   # driver_realsense's part the same
    with lk.System("cell") as cell:
        camera_out = camera(set_config=tuner.settings)
        detector(image=camera_out.current_state, depth=camera_out.depth)

`current_state` is the colour Image (an RGBD driver's colour too); the RGBD component adds `depth`, so every colour
camera's `current_state` is one port type. A hyperspectral camera's `current_state` is its spectral cube
(`HyperspectralCameraComponent`), a different type, so it has its own class and a colour component refuses its driver. `camera_info` (the optics) publishes when it may have changed: the first step, after a
set_config, a utility or a get_config. A camera has no `set_state`: a sensor's state is read, never set.

WHY no gimbal here: a PTZ camera's pan and tilt are joints, not optics; a gimbal is a servo-type component beside this
one when it is needed (the OBSBOT's twin drives them through JOINT_MODEL).
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out

from robot_components.diagnostics import CameraDiagnostics, HyperspectralCameraDiagnostics, RgbdCameraDiagnostics
from robot_components.driver_protocols import CameraDriver
from robot_components.part import PartComponent


class CameraComponent(PartComponent):
    """One camera on ports, any CameraDriver inside, colour only."""

    protocol = CameraDriver
    needs_depth = False
    # WHY a kind check: a hyperspectral driver's read is a cube, not an Image, and would publish on a sensor/Image port.
    kinds: tuple[str, ...] = ("rgb", "rgbd")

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
        if self.driver.kind not in self.kinds:
            fix = {"hyperspectral": "HyperspectralCameraComponent", "rgbd": "RgbdCameraComponent"}.get(
                self.driver.kind, "CameraComponent")
            raise TypeError(f"{type(self).__name__}(driver={type(self.driver).__name__}): the driver's kind is "
                            f"{self.driver.kind!r}, not one of {self.kinds}. Fix: {fix}(driver=...)")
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
        return {"current_state": image, "depth": depth, "camera_info": info}

    def dx_reading(self, reading: Any) -> Any:
        """A colour camera's spec (CameraDiagnostics) reads Images: an RGBD driver's frame gives its colour Image."""
        from robot_msgs.sensor import RgbdFrame

        return reading.color if isinstance(reading, RgbdFrame) else reading


class RgbdCameraComponent(CameraComponent):
    """A CameraComponent with a `depth` port: an RGBD driver's frame, split into its colour `current_state` and its
    `depth` (both robot_msgs Images). A driver whose `kind` is not "rgbd" is refused at activate."""

    needs_depth = True

    @dataclasses.dataclass(frozen=True)
    class Config(CameraComponent.Config):
        dx: RgbdCameraDiagnostics = RgbdCameraDiagnostics()

    depth = Out("sensor/Image")

    def dx_reading(self, reading: Any) -> Any:
        """RgbdCameraDiagnostics reads the whole RgbdFrame (its colour checks through `color`, plus valid depth)."""
        return reading


class HyperspectralCameraComponent(CameraComponent):
    """A camera whose read is a spectral cube: `current_state` is the cube itself (robot_drivers' SpectralFrame, `data`
    (lines, pixels, bands), `wavelengths` m, `header`), the rest as the colour camera (`camera_info`, CameraSettings on
    `set_config` / `current_config`). A driver whose `kind` is not "hyperspectral" is refused at activate.

    WHY `current_state` untyped (`object`): robot_msgs has no message for a spectral cube yet (robot_drivers PEP 0005
    proposes one for robot_msgs.sensor); SpectralFrame lives in robot_drivers, which this package's runtime does not
    import (docs/peps/0002). Type the port when robot_msgs carries it."""

    kinds = ("hyperspectral",)

    @dataclasses.dataclass(frozen=True)
    class Config(CameraComponent.Config):
        dx: HyperspectralCameraDiagnostics = HyperspectralCameraDiagnostics()

    current_state = Out(object)

    def dx_reading(self, reading: Any) -> Any:
        """HyperspectralCameraDiagnostics reads the cube itself."""
        return reading


__all__ = ["CameraComponent", "HyperspectralCameraComponent", "RgbdCameraComponent"]
