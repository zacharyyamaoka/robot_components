"""`CameraComponent`, `RgbdCameraComponent` and `HyperspectralCameraComponent`: one camera on the standard part ports, any
`CameraDriver` inside.

    from robot_components import RgbdCameraComponent
    from robot_models.interfaces import GenericCamera

    camera = RgbdCameraComponent(driver=GenericCamera("front", kind="rgbd"))   # driver_realsense's part the same
    with lk.System("cell") as cell:
        camera_out = camera(set_config=tuner.config)
        detector(image=camera_out.current_state, depth=camera_out.depth)

`current_state` is the colour Image (an RGBD driver's colour too); the RGBD component adds `depth`, so every colour
camera's `current_state` is one port type. A stream switched off (CameraConfig `depth_enabled` False, robot_msgs 0.37)
keeps its port and sends nothing on it: the driver's read is then the colour Image alone, `current_config` says depth is
off, and the diagnostics treat it as off on purpose (`RgbdCameraComponent.dx_spec`). A hyperspectral camera's `current_state` is its spectral cube
(`HyperspectralCameraComponent`), a different type, so it has its own class and a colour component refuses its driver. `camera_info` (the optics) publishes when it may have changed: the first step, after a
set_config, a utility or a get_config. A camera has no `set_state`: a sensor's state is read, never set.

WHY no gimbal here: a PTZ camera's pan and tilt are joints, not optics; a gimbal is a servo-type component beside this
one when it is needed (the OBSBOT's twin drives them through JOINT_MODEL).
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import In, Out
from like_keras.config import live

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
        dx: CameraDiagnostics = live(CameraDiagnostics())

    @dataclasses.dataclass
    class State(PartComponent.State):
        depth: Any = None  # the last depth Image (an RGBD driver's)
        camera_info: Any = None  # the optics, as last read

    set_config = In("sensor/CameraConfig", optional=True, fresh=True)
    current_state = Out("sensor/Image")
    current_config = Out("sensor/CameraConfig", retain=1)
    # WHY (docs/peps/0008, Zach 2026-12-11 "Foxglove level latency"): the camera's OWN encoded frame (a UVC
    # camera's MJPEG), so a viewer paints it as sent: no 6 MB bgr8 frame on the wire, no decode and re-encode on the
    # way. Published when the driver has `compressed()` (-> robot_msgs CompressedImage or None) and its frame is new;
    # a driver without it leaves the port silent. `current_state` stays the decoded Image for every other reader.
    compressed = Out("sensor/CompressedImage")

    machine = "camera.scxml"  # the part rows + inside operational: streaming or stream_off (off on purpose)

    def machine_inputs(self) -> dict[str, Any]:
        """`color_enabled`: the config in effect does not say colour is off (None counts as on)."""
        return {"color_enabled": getattr(self.state.current_config, "color_enabled", None) is not False}
    camera_info = Out("sensor/CameraInfo", retain=1)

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
        return {"current_state": image, "depth": depth, "camera_info": info, "compressed": self._new_compressed()}

    def _new_compressed(self) -> Any:
        """The driver's newest CompressedImage when it has `compressed()` and the frame is one not sent yet, else None
        (nothing sent). New = another object, or another stamp: a driver that hands back the same frame twice is
        not sent twice."""
        compressed = getattr(self.driver, "compressed", None)
        if compressed is None:
            return None
        frame, _ = self._call("compressed", compressed, refusal=False)
        if frame is None:
            return None
        last = self.__dict__.get("_rc_last_compressed")
        if last is not None and (last[0] is frame or last[1] == getattr(getattr(frame, "header", None), "stamp", None)):
            return None
        self.__dict__["_rc_last_compressed"] = (frame, getattr(getattr(frame, "header", None), "stamp", None))
        return frame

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
        dx: RgbdCameraDiagnostics = live(RgbdCameraDiagnostics())

    depth = Out("sensor/Image")


    machine = "rgbd_camera.scxml"  # the camera's, plus depth: streaming / colour_only / depth_only / stream_off

    def machine_inputs(self) -> dict[str, Any]:
        """The camera's, plus `depth_enabled`: the config in effect does not say depth is off (None counts as on)."""
        return {**super().machine_inputs(),
                "depth_enabled": getattr(self.state.current_config, "depth_enabled", None) is not False}

    def depth_off(self) -> bool:
        """The depth stream is off on purpose: the config in effect says `depth_enabled` False."""
        return getattr(self.state.current_config, "depth_enabled", None) is False

    def dx_spec(self) -> Any:
        """RgbdCameraDiagnostics, without its depth check while the depth stream is off on purpose. WHY (Zach's design,
        2026-12-11): a switched-off stream is a declared port that sends nothing, and the diagnostics treat it as off,
        not stale or missing. The other tasks keep their state (same names), so turning depth back on resumes."""
        spec = super().dx_spec()
        if not self.depth_off() or getattr(spec, "depth_valid", None) is None:
            return spec
        cached = self.__dict__.get("_rc_depth_off_spec")
        if cached is None or cached[0] is not spec:
            cached = (spec, dataclasses.replace(spec, depth_valid=None))
            self.__dict__["_rc_depth_off_spec"] = cached
        return cached[1]

    def dx_reading(self, reading: Any) -> Any:
        """RgbdCameraDiagnostics reads the whole RgbdFrame (its colour checks through `color`, plus valid depth). A
        driver whose depth stream is off reads the colour Image alone; the checks then read it as a frame without depth,
        so the colour checks (stamp, rate, blank) keep judging it."""
        from robot_msgs.sensor import Image

        if isinstance(reading, Image):
            return _ColourOnly(color=reading, depth=None, header=reading.header)
        return reading


@dataclasses.dataclass(frozen=True)
class _ColourOnly:
    """What the RGBD diagnostics read when the depth stream is off: the colour Image as `color`, no `depth`."""

    color: Any
    depth: Any
    header: Any


class HyperspectralCameraComponent(CameraComponent):
    """A camera whose read is a spectral cube: `current_state` is the cube itself (robot_drivers' SpectralFrame, `data`
    (lines, pixels, bands), `wavelengths` m, `header`), the rest as the colour camera (`camera_info`, CameraConfig on
    `set_config` / `current_config`). A driver whose `kind` is not "hyperspectral" is refused at activate.

    WHY `current_state` untyped (`object`): robot_msgs has no message for a spectral cube yet (robot_drivers PEP 0005
    proposes one for robot_msgs.sensor); SpectralFrame lives in robot_drivers, which this package's runtime does not
    import (docs/peps/0002). Type the port when robot_msgs carries it."""

    kinds = ("hyperspectral",)

    @dataclasses.dataclass(frozen=True)
    class Config(CameraComponent.Config):
        dx: HyperspectralCameraDiagnostics = live(HyperspectralCameraDiagnostics())

    current_state = Out(object)

    def dx_reading(self, reading: Any) -> Any:
        """HyperspectralCameraDiagnostics reads the cube itself."""
        return reading


__all__ = ["CameraComponent", "HyperspectralCameraComponent", "RgbdCameraComponent"]
