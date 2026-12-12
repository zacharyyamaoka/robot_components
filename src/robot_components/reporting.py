"""The robot domain's reporting, on ports a component declares itself (like_keras CONTRACT §15 A75).

like_keras gives a component no log, health or metrics port; it hands the component what the runtime saw through hooks
(`runtime_report`, `log_record`, `forward_raised`). This module is what the robot domain makes of them, robot_msgs only,
so the hardware tree (robot_components.hardware, .hardware_interface) uses it without loading RobotComponent's cell:

- `log_message(record)`: a stdlib log line as a robot_msgs LogRecord (what every `log` port carries);
- `runtime_condition(report)`: like_keras's health facility's rule until A75 (CONTRACT §15 A22), as (level, code, message);
- `Reports`: a mixin for a component that declares any of `diagnostics`, `log`, `metrics` (monitor ports) and has no
  diagnostics of its own to compute: the runtime's condition is its diagnostics. RobotComponent rolls it up with its
  own findings instead (robot.py).
"""

from __future__ import annotations

import logging
from typing import Any

SEVERITY = {"ok": 0, "unknown": 1, "warn": 2, "error": 3}  # what "the worse" of two levels means (like_keras A22)


def log_message(record: logging.LogRecord) -> Any:
    """A stdlib log record (`self.log`'s) as a robot_msgs LogRecord: its path (the logger's name, the component's
    path), the step it was logged in, its level, its text; a coded event's code and args ride in header.meta."""
    from robot_msgs.std import Header, LogRecord

    meta = getattr(record, "lk_event_meta", None)
    return LogRecord(header=Header(stamp=record.created, meta=meta) if meta else Header(stamp=record.created),
                     path=record.name, tick=int(getattr(record, "lk_tick", 0)), level=record.levelno,
                     message=record.getMessage())


REPORT_WINDOW_S = 1.0  # like_keras reports "about once a second" (CONTRACT §15 A75)
OVERRUN_WARN_SHARE = 0.01  # skipped ticks above 1 % of the ticks a report expected warn


def period_of(component) -> float | None:
    """The component's tick period in seconds, or None. WHY (2026-12-11): like_keras' Component has ``period()`` as a METHOD
    (CONTRACT §15 A20) while its runtime record keeps ``period`` as a number; ``getattr(self, "period")`` handed the bound method
    to ``overrun_is_a_problem``, whose ``period_s > 0`` raised TypeError inside every component's ``runtime_report``."""
    value = getattr(component, "period", None)
    if callable(value):
        try:
            value = value()
        except Exception:  # noqa: BLE001  WHY: before activate it may not know its group yet
            return None
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def overrun_is_a_problem(overruns: int, period_s: float | None = None) -> bool:
    """Skipped ticks as a pattern, not one late tick under ordinary host load.

    WHY (2026-12-11, live on fdcanusb 272813EF): six boards at 99.7 Hz with no gap over 20 ms flickered warn/ok on "1 ticks
    skipped" at host load ~20; amber is for a real problem only (Zach's UI rule). A single late tick is the part's own max-gap
    limit's to judge (ServoComponent: warn above 0.06 s). With the tick period known, more than 1 % of the window's ticks warns
    (100 Hz: 1 skip ok, 2 warn; a 2 Hz part's one skip is half its ticks: warn); without it, two or more."""
    if overruns <= 0:
        return False
    if period_s and period_s > 0:
        return overruns > OVERRUN_WARN_SHARE * max(1.0, REPORT_WINDOW_S / period_s)
    return overruns > 1


def runtime_condition(report: Any, period_s: float | None = None) -> tuple[str, str, str] | None:
    """What the runtime saw this period (a like_keras RuntimeReport), as (level, code, message), or None: an exception,
    then a logged error, a stale input, skipped ticks (as a pattern: `overrun_is_a_problem`; the count since start stays
    on the metrics port), a warning. `period_s`: the component's tick period, when known."""
    if report.error:
        return "error", "Exception", report.error
    if report.logged_error:
        return "error", "ErrorLogged", report.logged_error
    if report.stale_inputs:
        return "warn", "InputStale", f"stale: {', '.join(report.stale_inputs)}"
    if overrun_is_a_problem(report.overruns, period_s):
        share = f" ({report.overruns * period_s / REPORT_WINDOW_S:.0%} of this second's ticks)" if period_s else ""
        return "warn", "Overrun", f"{report.overruns} ticks skipped{share}"
    if report.warning:
        return "warn", "WarningLogged", report.warning
    return None


def metrics_message(report: Any) -> Any:
    """The runtime's numbers as a robot_msgs Metrics record."""
    from robot_msgs.std import Header, Metrics

    return Metrics(header=Header(stamp=report.now), path=report.path, names=tuple(report.numbers),
                   values=[float(value) for value in report.numbers.values()])


class Reports:
    """Mixin for an lk.Component that declares any of `diagnostics`, `log`, `metrics` and whose health is what the
    runtime saw (no findings of its own): the facilities' behaviour until like_keras A75, on the robot domain's names."""

    def log_record(self, record: logging.LogRecord) -> None:
        if "log" in type(self)._lk_ports:
            self.send("log", log_message(record))

    def runtime_report(self, report: Any) -> None:
        from robot_msgs.std import DiagnosticRecord, Header

        ports = type(self)._lk_ports
        if "metrics" in ports:
            self.send("metrics", metrics_message(report))
        if "diagnostics" in ports:
            level, code, message = runtime_condition(report, period_of(self)) or (
                ("unknown" if report.mode == "initialization" else "ok"), "", "")
            self.send("diagnostics", DiagnosticRecord(
                header=Header(stamp=report.now), path=report.path, level=level, code=code, message=message,
                mode=report.mode, expected_period_s=1.0, uptime_s=report.uptime_s, stale_inputs=report.stale_inputs))


__all__ = ["OVERRUN_WARN_SHARE", "SEVERITY", "Reports", "log_message", "metrics_message", "overrun_is_a_problem",
           "runtime_condition"]
