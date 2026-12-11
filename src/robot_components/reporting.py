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


def runtime_condition(report: Any) -> tuple[str, str, str] | None:
    """What the runtime saw this period (a like_keras RuntimeReport), as (level, code, message), or None: an exception,
    then a logged error, a stale input, skipped ticks, a warning."""
    if report.error:
        return "error", "Exception", report.error
    if report.logged_error:
        return "error", "ErrorLogged", report.logged_error
    if report.stale_inputs:
        return "warn", "InputStale", f"stale: {', '.join(report.stale_inputs)}"
    if report.overruns:
        return "warn", "Overrun", f"{report.overruns} ticks skipped"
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
            level, code, message = runtime_condition(report) or (
                ("unknown" if report.mode == "initialization" else "ok"), "", "")
            self.send("diagnostics", DiagnosticRecord(
                header=Header(stamp=report.now), path=report.path, level=level, code=code, message=message,
                mode=report.mode, expected_period_s=1.0, uptime_s=report.uptime_s, stale_inputs=report.stale_inputs))


__all__ = ["SEVERITY", "Reports", "log_message", "metrics_message", "runtime_condition"]
