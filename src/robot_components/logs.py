"""A stdlib log line as a robot_msgs LogRecord: what every robot component's `log` port carries (like_keras A75).

Its own module, robot_msgs only, so the hardware tree (robot_components.hardware) uses it without loading RobotComponent's
cell (the state machine, robot_diagnostics).
"""

from __future__ import annotations

import logging
from typing import Any


def log_message(record: logging.LogRecord) -> Any:
    """A stdlib log record (`self.log`'s) as a robot_msgs LogRecord: its path (the logger's name, the component's
    path), the step it was logged in, its level, its text; a coded event's code and args ride in header.meta."""
    from robot_msgs.std import Header, LogRecord

    meta = getattr(record, "lk_event_meta", None)
    return LogRecord(header=Header(stamp=record.created, meta=meta) if meta else Header(stamp=record.created),
                     path=record.name, tick=int(getattr(record, "lk_tick", 0)), level=record.levelno,
                     message=record.getMessage())


__all__ = ["log_message"]
