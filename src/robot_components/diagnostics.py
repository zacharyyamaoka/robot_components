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

from robot_diagnostics import (
    CameraDiagnostics,
    CanBusDiagnostics,
    ComputerDiagnostics,
    Diagnostics,
    ImuDiagnostics,
    RgbdCameraDiagnostics,
    ServoDiagnostics,
    diagnose,
    initial_state,
    observe,
)
from robot_diagnostics.live import health_of


def dx_due(now_s: float, last_evaluated_s: float | None, period_s: float) -> bool:
    """Whether the diagnostics evaluate this step: never evaluated, the period has passed, or no clock moves.

    WHY `now_s <= 0` is every step: like_keras' eager `update()` has no clock (now() is 0.0), so each update is one
    deliberate step a script or a test takes, and it gets a fresh record. WHY a period of 0 is every step: the
    configurable way to ask for it in a running system."""
    if last_evaluated_s is None or now_s <= 0.0 or period_s <= 0.0:
        return True
    return now_s - last_evaluated_s >= period_s


__all__ = ["CameraDiagnostics", "CanBusDiagnostics", "ComputerDiagnostics", "Diagnostics", "ImuDiagnostics",
           "RgbdCameraDiagnostics", "ServoDiagnostics", "diagnose", "dx_due", "health_of", "initial_state", "observe"]
