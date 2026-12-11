"""The cell's diagnostics() box: robot_diagnostics' per-type specs and its pure functions, plus the cell's ~1 Hz cadence.

    from robot_components import ServoDiagnostics, ServoComponent
    from robot_components.diagnostics import initial_state, observe, diagnose

    spec = ServoDiagnostics()                                         # pure data: each field a task with its thresholds
    dx_state = observe(spec, initial_state(spec), servo_state, now)   # every read: cheap, plain data
    diagnose(spec, dx_state, now, path="cell.j1")[0]                  # the rollup DiagnosticRecord (then one per task)
    ServoComponent(driver=..., dx=spec)                               # a component carries its spec in its Config

The specs and the functions are robot_diagnostics' (`robot_diagnostics.live`, its PEP 0002), re-exported here so a
component's callers name them where they name the component. What stays robot_components' own is the cadence:
`dx_due`, when the component's diagnostics() box runs (Config.dx_period_s, ~1 Hz).

Zach, Daily Note 2026-12-10: "ok so 100% lets have these live inside of the component"; "it should emit it dx_state that
you save in the state of the component. then you can always basically compute it live each time"; "the standard way I
would say is in a component callback on like 1 hz". This module was a placeholder evaluator in the same shape until
robot_diagnostics 0.2.0 shipped those specs on robot_msgs alone (docs/peps/0002, amendment 2026-12-10).
"""

from __future__ import annotations

from dataclasses import dataclass

from robot_diagnostics import (
    CameraDiagnostics,
    CanBusDiagnostics,
    ComputerDiagnostics,
    Diagnostics,
    ImuDiagnostics,
    Limits,
    RgbdCameraDiagnostics,
    ServoDiagnostics,
    diagnose,
    initial_state,
    observe,
)
from robot_diagnostics.live import health_of
from robot_diagnostics.live.specs import GAP_FACTOR, STALE_ERROR_S
from robot_diagnostics.live.tasks import Heartbeat, Staleness

at_most = Limits.at_most

# WHY these two specs live here, not in robot_diagnostics (2026-12-10, Milestone 1 parts): robot_diagnostics has no spec for a
# conveyor or a hyperspectral camera yet. They are pure data in its shape, built from its task kinds, so moving them there later
# is a cut and paste (then re-export them like the others).

# WHY 50 Hz: the belt is a moteus board in velocity mode, the servo's loop (robot_diagnostics SERVO_HZ, the catalog's driver.loop_rate).
CONVEYOR_HZ = 50.0


@dataclass(frozen=True)
class ConveyorDiagnostics(Diagnostics):
    """A conveyor's live diagnostics from its robot_msgs ``JointState`` readings (travel m, speed m/s): is it answering, and
    is its stamp moving. WHY no rate or effort task: a belt's loop rate is its host's, and its drive force has no cap in the
    reading to judge it against (ConveyorSettings caps speed and acceleration only)."""

    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / CONVEYOR_HZ), limits_from="proposed")
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / CONVEYOR_HZ),
                                        limits_from="proposed", title="reading stamp")


@dataclass(frozen=True)
class HyperspectralCameraDiagnostics(CameraDiagnostics):
    """A hyperspectral camera's live diagnostics from its spectral cubes (robot_drivers' SpectralFrame: ``data`` (lines,
    pixels, bands) and a ``header``): the colour camera's checks, with blank read over the cube.

    WHY no frame rate and a 1 s stamp warn (agent, 2026-12-10): a cube is ``lines`` pushbroom lines, so its period is lines / line
    rate, set per camera (the CHNSpec's 64 lines at its AcquisitionFrameRate); 30 fps would warn on every working one."""

    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=1.0), limits_from="proposed")
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=1.0), limits_from="proposed",
                                        title="cube stamp")
    frame_rate: None = None


# WHY 1 Hz (agent, 2026-12-10): a relay switch has no control loop to match (unlike the servo's and the belt's 50 Hz), so its
# slowest sane read is the cell's diagnostics cadence (Config.dx_period_s, 1 s); a component placed faster only warns later
# than it could. The warn is GAP_FACTOR periods, as every spec here.
SWITCH_HZ = 1.0


@dataclass(frozen=True)
class SwitchDiagnostics(Diagnostics):
    """A switch's live diagnostics from its robot_msgs ``SwitchState`` readings (on, as the device reads it back): is it
    answering, and is its stamp moving.

    WHY here, not in robot_diagnostics (2026-12-10, the switch part type): robot_diagnostics has no switch spec yet; this
    is pure data in its shape from its task kinds, so moving it there is a cut and paste. WHY no "read back what was
    asked" task: the driver already raises when the relay reads back other than commanded (driver_iot_relay's
    LightPart), and the component holds that as `state.refusal`; a watchdog switching it off is the device working."""

    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / SWITCH_HZ), limits_from="proposed")
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / SWITCH_HZ),
                                        limits_from="proposed", title="reading stamp")


def dx_due(now_s: float, last_evaluated_s: float | None, period_s: float) -> bool:
    """Whether the diagnostics evaluate this step: never evaluated, the period has passed, or no clock moves.

    WHY `now_s <= 0` is every step: like_keras' eager `update()` has no clock (now() is 0.0), so each update is one
    deliberate step a script or a test takes, and it gets a fresh record. WHY a period of 0 is every step: the
    configurable way to ask for it in a running system."""
    if last_evaluated_s is None or now_s <= 0.0 or period_s <= 0.0:
        return True
    return now_s - last_evaluated_s >= period_s


__all__ = ["CONVEYOR_HZ", "SWITCH_HZ", "SwitchDiagnostics", "CameraDiagnostics", "CanBusDiagnostics", "ComputerDiagnostics", "ConveyorDiagnostics",
           "Diagnostics", "HyperspectralCameraDiagnostics", "ImuDiagnostics", "RgbdCameraDiagnostics", "ServoDiagnostics",
           "diagnose", "dx_due", "health_of", "initial_state", "observe"]
