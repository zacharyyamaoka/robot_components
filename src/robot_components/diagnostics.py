"""The cell's diagnostics() box: per-type specs that are plain frozen data, and one pure function that evaluates them.

    from robot_components import ServoDiagnostics, ServoComponent
    from robot_components.diagnostics import evaluate

    spec = ServoDiagnostics(max_temperature_c=50.0)               # thresholds are fields; tune by building or replace()
    evaluate(spec, {"reading": servo_state, "settings": servo_settings, "unchanged_steps": 0})
    # -> None (healthy) or ("warn", "OverTemperature", "61 C is over 50 C")
    ServoComponent(driver=..., dx=spec)                            # a component carries its spec in its Config

Zach, Daily Note 2026-12-10: "I guess you can almost have like standard CameraDigaoinstics though etc so then all each
thing needs to do is kinda define the variables for the diagnistics. and then if you want to extend it you can always do
that etc. for your partiuclar part. ... CameraDiaginstics which btw is basically just like pure data"; "it should emit
it dx_state that you save in the state of the component. then you can always basically compute it live each time";
"the standard way I would say is in a component callback on like 1 hz".

So a spec declares:
- **variables**: a name, where its value lives in the component's saved state (a dotted path from one of the saved
  sources: a servo's `reading`, `settings`, `unchanged_steps`; a camera's `image`, `depth`), a reduction from a fixed
  set (`REDUCTIONS`), and a display unit;
- **thresholds**: ordinary dataclass fields (`max_temperature_c: float = 80.0`);
- **limits**: which variable, above / below which threshold (a number, or the name of a threshold field, optionally
  scaled by another variable), the level and code it reports. Worst first: the first limit that fires is the finding.

A part extends its type's spec by subclassing it (more fields, `limits = (*Base().limits, Limit(...))`) or tunes it with
`dataclasses.replace`. A spec naming an undeclared variable or threshold is refused when built.

`evaluate` reads only the saved state it is given, so the component calls it on a slow cadence (`dx_due`, ~1 Hz by
default) while every step only saves the latest reading (cheap).

WHY here and not in robot_diagnostics (2026-12-10): robot_diagnostics' own pure-data rebuild (`initial_state` /
`observe` / `diagnose` over `ServoDiagnostics`, branch `dx-state` in /home/bam/robot_diagnostics-dx) had not landed when
this was written, and robot_components may depend on robot_msgs and like_keras only (docs/peps/0002). This is the
smallest evaluator the cell needs, in the same shape; when robot_diagnostics ships its specs and evaluator on
robot_msgs alone, these specs move there and this module becomes the re-export.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Any, Mapping

Finding = tuple[str, str, str]  # (level, code, message): one diagnostic rule's verdict; None is healthy

REDUCTIONS = ("value", "first", "abs_first", "present", "range", "positive_fraction")
"""How a variable's raw value becomes one number: `value` (a scalar as is), `first` (the first element of an array,
as a servo's per-joint fields), `abs_first` (its magnitude), `present` (1.0 when not None), `range` (max - min of an
array: 0 for a blank image), `positive_fraction` (the share of elements > 0: valid depth pixels)."""

DEGREES_PER_RADIAN = 180.0 / math.pi
# WHY (Zach, 2026-11-11, feedback_angles_in_degrees): angles shown to Zach are degrees; code and data stay SI and convert
# at the display edge, which for a diagnostic is its message.
SHOWN_AS = {"rad": (DEGREES_PER_RADIAN, "deg"), "rad/s": (DEGREES_PER_RADIAN, "deg/s")}


@dataclasses.dataclass(frozen=True)
class Variable:
    """One value a spec watches: `name`, its dotted `source` in the saved state, its `reduce` (REDUCTIONS), its `unit`
    (SI; shown converted, angles in degrees)."""

    name: str
    source: str
    reduce: str = "first"
    unit: str = ""

    def __post_init__(self) -> None:
        if self.reduce not in REDUCTIONS:
            raise ValueError(f"Variable({self.name!r}).reduce={self.reduce!r}: one of {REDUCTIONS}")


@dataclasses.dataclass(frozen=True)
class Limit:
    """One rule: `variable` above / below a threshold reports (`level`, `code`, `message`).

    `above` / `below`: a number or the name of a threshold field of the spec. `scale`: a variable the threshold is
    multiplied by (effort over 0.98 x max_effort); when that variable is missing or 0 the rule is skipped.
    `inclusive`: >= / <= instead of > / <. `code_value`: append the value to the code (`ServoFault.33`). `message`
    may use `{value}` and `{limit}`, both shown with their unit."""

    variable: str
    code: str
    level: str = "warn"
    above: float | str | None = None
    below: float | str | None = None
    scale: str | None = None
    inclusive: bool = False
    code_value: bool = False
    message: str = "{value} is out of its limit {limit}"


@dataclasses.dataclass(frozen=True)
class PartDiagnostics:
    """A part type's diagnostics spec, pure data: its thresholds (fields), `variables` and `limits`."""

    stale_steps: int = 3  # steps in a row the reading's stamp has not moved: stale
    variables: tuple[Variable, ...] = ()
    limits: tuple[Limit, ...] = ()

    def __post_init__(self) -> None:
        declared = {variable.name for variable in self.variables}
        thresholds = {field.name for field in dataclasses.fields(self)} - {"variables", "limits"}
        for limit in self.limits:
            if limit.variable not in declared:
                raise ValueError(f"{type(self).__name__}: limit {limit.code!r} watches {limit.variable!r}, which is "
                                 f"not one of its variables {sorted(declared)}")
            if limit.scale is not None and limit.scale not in declared:
                raise ValueError(f"{type(self).__name__}: limit {limit.code!r} scales by {limit.scale!r}, which is "
                                 f"not one of its variables {sorted(declared)}")
            for bound in (limit.above, limit.below):
                if isinstance(bound, str) and bound not in thresholds:
                    raise ValueError(f"{type(self).__name__}: limit {limit.code!r} names threshold {bound!r}, which is "
                                     f"not one of its fields {sorted(thresholds)}")


# ------------------------------------------------------------------------------------------------ the standard types

SERVO_VARIABLES = (
    Variable("state_present", "reading", "present"),
    Variable("fault", "reading.fault"),
    Variable("temperature", "reading.temperature", unit="C"),
    Variable("unchanged_steps", "unchanged_steps", "value", unit="steps"),
    Variable("effort", "reading.effort", "abs_first", unit="N.m"),
    Variable("max_effort", "settings.max_effort", "value", unit="N.m"),
    Variable("velocity", "reading.velocity", "abs_first", unit="rad/s"),
    Variable("max_velocity", "settings.max_velocity", "value", unit="rad/s"),
)
SERVO_LIMITS = (
    Limit("state_present", "NoState", "error", below=1.0, message="the driver returned no state"),
    Limit("fault", "ServoFault", "error", above=0.0, code_value=True, message="the driver reports fault {value}"),
    Limit("temperature", "OverTemperature", above="max_temperature_c", message="{value} is over {limit}"),
    Limit("unchanged_steps", "StateStale", above="stale_steps", inclusive=True,
          message="the state's stamp has not moved for {value}"),
    Limit("effort", "EffortSaturated", above="saturation_fraction", scale="max_effort", inclusive=True,
          message="effort {value} is at its limit {limit}"),
    Limit("velocity", "OverSpeed", above="overspeed_fraction", scale="max_velocity",
          message="velocity {value} is over its limit {limit}"),
)


@dataclasses.dataclass(frozen=True)
class ServoDiagnostics(PartDiagnostics):
    """A servo's diagnostics: saved sources `reading` (ServoState), `settings` (ServoSettings), `unchanged_steps`."""

    max_temperature_c: float = 80.0  # WHY 80 C: moteus r4.11's derating starts at 50 C over a 30 C ambient
    saturation_fraction: float = 0.98  # |effort| at this fraction of max_effort or more: saturated
    overspeed_fraction: float = 1.1  # |velocity| over max_velocity by more than this: over speed
    variables: tuple[Variable, ...] = SERVO_VARIABLES
    limits: tuple[Limit, ...] = SERVO_LIMITS


CAMERA_VARIABLES = (
    Variable("frame_present", "image", "present"),
    Variable("depth_present", "depth", "present"),
    Variable("unchanged_steps", "unchanged_steps", "value", unit="steps"),
    Variable("pixel_range", "image.data", "range"),
    Variable("valid_depth_fraction", "depth.data", "positive_fraction", unit="fraction"),
)
NO_FRAME = Limit("frame_present", "NoFrame", "error", below=1.0, message="the driver returned no frame")
NO_DEPTH = Limit("depth_present", "NoDepth", "error", below=1.0,
                 message="an RGBD camera's driver returned a frame without depth")
CAMERA_LIMITS = (
    Limit("unchanged_steps", "FrameStale", above="stale_steps", inclusive=True,
          message="the frame's stamp has not moved for {value}"),
    Limit("pixel_range", "BlankImage", below=0.0, inclusive=True,
          message="every pixel is the same: covered lens, dark scene or a dead stream"),
    Limit("valid_depth_fraction", "DepthMostlyInvalid", below="min_valid_depth_fraction",
          message="only {value} of depth pixels are valid"),
)


@dataclasses.dataclass(frozen=True)
class CameraDiagnostics(PartDiagnostics):
    """A colour camera's diagnostics: saved sources `image` (Image), `depth` (Image or None), `unchanged_steps`."""

    min_valid_depth_fraction: float = 0.5  # fewer valid (> 0 m) depth pixels than this: mostly invalid
    variables: tuple[Variable, ...] = CAMERA_VARIABLES
    limits: tuple[Limit, ...] = (NO_FRAME, *CAMERA_LIMITS)


@dataclasses.dataclass(frozen=True)
class RgbdCameraDiagnostics(CameraDiagnostics):
    """An RGBD camera's: a camera's, and a frame without depth is an error."""

    limits: tuple[Limit, ...] = (NO_FRAME, NO_DEPTH, *CAMERA_LIMITS)


# ------------------------------------------------------------------------------------------------ the pure functions


def _resolve(saved: Mapping[str, Any], source: str) -> Any:
    root, *rest = source.split(".")
    value = saved.get(root)
    for name in rest:
        value = getattr(value, name, None) if value is not None else None
    return value


def _reduce(raw: Any, how: str) -> float | None:
    if how == "present":
        return 0.0 if raw is None else 1.0
    if raw is None:
        return None
    if how == "value" or not (hasattr(raw, "reshape") or hasattr(raw, "__len__")):
        return float(raw)  # a scalar where an array was declared reads as itself
    flat = raw.reshape(-1) if hasattr(raw, "reshape") else list(raw)
    if not len(flat):
        return None
    if how in ("first", "abs_first"):
        first = float(flat[0])
        return abs(first) if how == "abs_first" else first
    if how == "range":
        return float(flat.max()) - float(flat.min()) if hasattr(flat, "max") else float(max(flat)) - float(min(flat))
    return float((flat > 0).mean()) if hasattr(flat, "mean") else sum(item > 0 for item in flat) / len(flat)


def variables_of(spec: PartDiagnostics, saved: Mapping[str, Any]) -> dict[str, float | None]:
    """Every variable the spec declares, as one number (None when its source is missing)."""
    return {variable.name: _reduce(_resolve(saved, variable.source), variable.reduce) for variable in spec.variables}


def shown(value: float, unit: str) -> str:
    """A value with its unit as a person reads it: angles in degrees, fractions in percent."""
    if unit == "fraction":
        return f"{value:.0%}"
    factor, unit = SHOWN_AS.get(unit, (1.0, unit))
    return f"{value * factor:.4g} {unit}".rstrip()


def _bound(spec: PartDiagnostics, bound: float | str | None, scale: float | None) -> float | None:
    if bound is None:
        return None
    number = float(getattr(spec, bound) if isinstance(bound, str) else bound)
    return number * scale if scale is not None else number


def evaluate(spec: PartDiagnostics, saved: Mapping[str, Any]) -> Finding | None:
    """The finding the spec gives for the saved state: None when healthy, else (level, code, message) of the first
    limit that fires (limits are declared worst first). A limit whose variable is missing does not fire."""
    values = variables_of(spec, saved)
    units = {variable.name: variable.unit for variable in spec.variables}
    for limit in spec.limits:
        value = values[limit.variable]
        scale = values[limit.scale] if limit.scale is not None else None
        if value is None or (limit.scale is not None and not scale):
            continue
        above, below = _bound(spec, limit.above, scale), _bound(spec, limit.below, scale)
        over = above is not None and (value >= above if limit.inclusive else value > above)
        under = below is not None and (value <= below if limit.inclusive else value < below)
        if over or under:
            unit = units[limit.variable]
            bound = above if over else below
            code = f"{limit.code}.{int(value)}" if limit.code_value else limit.code
            return limit.level, code, limit.message.format(value=shown(value, unit), limit=shown(bound, unit))
    return None


def dx_due(now_s: float, last_evaluated_s: float | None, period_s: float) -> bool:
    """Whether the diagnostics evaluate this step: never evaluated, the period has passed, or no clock moves.

    WHY `now_s <= 0` is every step: like_keras' eager `update()` has no clock (now() is 0.0), so each update is one
    deliberate step a script or a test takes, and it gets a fresh record. WHY a period of 0 is every step: the
    configurable way to ask for it in a running system."""
    if last_evaluated_s is None or now_s <= 0.0 or period_s <= 0.0:
        return True
    return now_s - last_evaluated_s >= period_s


__all__ = ["REDUCTIONS", "CameraDiagnostics", "Finding", "Limit", "PartDiagnostics", "RgbdCameraDiagnostics", "ServoDiagnostics",
           "Variable", "dx_due", "evaluate", "shown", "variables_of"]
