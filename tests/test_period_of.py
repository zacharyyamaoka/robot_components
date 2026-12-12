"""A like_keras Component's period() is a method: the runtime report must read it as a number (2026-12-11: TypeError in every
component's runtime_report, `'>' not supported between instances of 'method' and 'int'`)."""

from robot_components.reporting import overrun_is_a_problem, period_of


class WithMethod:
    def period(self) -> float:
        return 0.01


class WithNumber:
    period = 0.5


class WithNothing:
    pass


def test_period_of_reads_a_method_a_number_or_nothing():
    assert period_of(WithMethod()) == 0.01
    assert period_of(WithNumber()) == 0.5
    assert period_of(WithNothing()) is None


def test_overruns_judge_with_the_methods_period():
    # 100 Hz: one skipped tick in the window is fine, a pattern warns
    assert overrun_is_a_problem(1, period_of(WithMethod())) is False
    assert overrun_is_a_problem(50, period_of(WithMethod())) is True
