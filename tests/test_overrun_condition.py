"""Skipped ticks are a problem when they are a pattern, not one late tick under ordinary host load.

WHY (2026-12-11, live on fdcanusb 272813EF): every board's diagnostics flickered warn/ok on "1 ticks skipped" at host load ~20 on
24 cores while each board read at 99.7 Hz with no gap over 20 ms; Zach's UI rule is that amber means a real problem only. A
single late tick is already judged by the part's own max-gap limit (ServoComponent: warn above 0.06 s); this check warns on a
pattern: more than one skipped tick in a report, or more than 1 % of the ticks the report expected."""

from __future__ import annotations

from like_keras.component import RuntimeReport

from robot_components.reporting import runtime_condition


def report(overruns: int) -> RuntimeReport:
    return RuntimeReport(path="cell.can11", now=10.0, mode="operational", uptime_s=10.0,
                         numbers={"steps": 1000.0, "overruns": float(overruns)}, overruns=overruns)


def test_one_skipped_tick_in_a_second_at_100_hz_is_not_a_problem():
    assert runtime_condition(report(1), period_s=0.01) is None


def test_two_skipped_ticks_every_second_is_a_problem_and_says_how_many():
    level, code, message = runtime_condition(report(2), period_s=0.01)
    assert (level, code) == ("warn", "Overrun") and message.startswith("2 ticks skipped"), message


def test_a_slow_part_still_warns_on_a_single_skip_when_it_is_over_one_percent():
    # a 2 Hz part that skips 1 of its 2 ticks lost half a second: real
    level, code, message = runtime_condition(report(1), period_s=0.5)
    assert (level, code) == ("warn", "Overrun"), message


def test_without_a_period_one_skip_is_still_tolerated_and_two_warn():
    assert runtime_condition(report(1)) is None
    assert runtime_condition(report(2))[1] == "Overrun"


def test_an_exception_still_wins_over_everything():
    broken = RuntimeReport(path="p", now=1.0, mode="operational", uptime_s=1.0, numbers={}, overruns=5, error="boom")
    assert runtime_condition(broken, period_s=0.01)[:2] == ("error", "Exception")
