"""LifecycleBridge: lifecycle as ports (PEP 0010). A behaviour tree, or any upstream component, asks for a lifecycle
transition by sending a robot_msgs `std/LifecycleRequest`; the bridge applies it through like_keras A88's own verbs
(`deployment.lifecycle.set`, a manager's startup / pause / resume / reset / shutdown) and answers on the request
stream's `interaction/UserResponse`, matched by `request_id`.

Zach, 2026-12-12 (like_keras reports/component-lifecycle-proposals-2026-12-12.html): proposal 4 as an adapter over
A88's verbs, never a second lifecycle.

Held red until robot_components.lifecycle_bridge exists; written before it and not edited after.
"""

from __future__ import annotations

import dataclasses
import time

import like_keras as lk
import pytest
from like_keras import managed
from robot_msgs.std import Header, LifecycleRequest
from robot_msgs.std import lifecycle_request as vocabulary

from robot_components import LifecycleBridge

PLAN: dict = {}  # what the scripted sender sends: {tick: LifecycleRequest} (lockstep) or {"next": request} (real time)


@pytest.fixture(autouse=True)
def _clean():
    PLAN.clear()


def ask(verb: str, target: str, request_id: str, kind: str = "component") -> LifecycleRequest:
    return LifecycleRequest(header=Header(0.0), request_id=request_id, source="test_tree", text=f"{verb} {target}",
                            kind=kind, target=target, verb=verb)


def wait_for(predicate, timeout_s: float = 5.0, what: str = "") -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, f"timed out waiting for {what or predicate}"
        time.sleep(0.005)


class Sender(lk.Component):
    """A scripted upstream (a behaviour tree leaf's stand-in): sends PLAN's requests."""

    request = lk.Out("std/LifecycleRequest")

    def forward(self):
        tick = round(self.now() * 100)
        if tick in PLAN:
            return PLAN.pop(tick)
        return PLAN.pop("next", None)


class Servo(lk.Component):
    """Servo-like: notes when it is stepped, and its lifecycle hooks."""

    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        stamps: list = dataclasses.field(default_factory=list)
        hooks: list = dataclasses.field(default_factory=list)

    def configure(self) -> None:
        self.state.hooks.append("configure")

    def activate(self) -> None:
        self.state.hooks.append("activate")

    def deactivate(self) -> None:
        self.state.hooks.append("deactivate")

    def cleanup(self) -> None:
        self.state.hooks.append("cleanup")

    def forward(self):
        self.state.stamps.append(round(self.now(), 3))
        return len(self.state.stamps)


class Heard(lk.Component):
    """Every UserResponse the bridge sends, in order."""

    response = lk.In("interaction/UserResponse", fresh=True, optional=True)

    @dataclasses.dataclass
    class State:
        responses: list = dataclasses.field(default_factory=list)

    def forward(self, response=None):
        if response is not None:
            self.state.responses.append(response)


def rig(realtime: bool):
    system = lk.System("rig")
    sender = system.add(Sender(), "sender")
    bridge = system.add(LifecycleBridge(), "bridge", lifecycle_request=sender.request)
    servo = system.add(Servo(), "servo")
    heard = system.add(Heard(), "heard", response=bridge.lifecycle_response)
    deployment = lk.Deployment(system, realtime=realtime)
    deployment.place(sender, bridge, heard, hz=100.0)
    deployment.place(servo, hz=100.0)
    return deployment, servo, heard


def by_id(heard) -> dict:
    return {response.request_id: response for response in heard.state.responses}


# ---------------------------------------------------------------- the ports


def test_its_ports_pair_as_lk_call_pairs_them():
    """`X_request` in, `X_response` out: like_keras A74's `lk call` pairs them and matches by request_id."""
    assert set(LifecycleBridge._lk_ins) == {"lifecycle_request"}
    assert set(LifecycleBridge._lk_outs) == {"lifecycle_response"}


def test_the_message_vocabulary_is_a88s_byte_for_byte():
    assert vocabulary.TRANSITIONS == managed.TRANSITIONS
    assert vocabulary.MANAGER_VERBS == managed.MANAGER_VERBS


# ---------------------------------------------------------------- one component, under lockstep


def test_a_scripted_sender_pauses_and_resumes_a_servo_through_the_bridge():
    deployment, servo, heard = rig(realtime=False)
    PLAN.update({10: ask("deactivate", "rig.servo", "pause-1"), 30: ask("activate", "rig.servo", "resume-1")})
    deployment.start(until=0.6)
    stamps = servo.state.stamps
    assert any(stamp <= 0.09 for stamp in stamps) and any(stamp >= 0.4 for stamp in stamps), stamps
    assert not [stamp for stamp in stamps if 0.14 <= stamp <= 0.29], stamps  # inactive: not stepped
    assert servo.state.hooks.count("configure") == 1  # activate after deactivate never re-configures (A88)
    answers = by_id(heard)
    assert set(answers) == {"pause-1", "resume-1"}
    assert (answers["pause-1"].status, answers["pause-1"].header.meta["state"]) == ("done", "inactive")
    assert (answers["resume-1"].status, answers["resume-1"].header.meta["state"]) == ("done", "active")


def test_an_illegal_edge_is_refused_with_a88s_own_words():
    deployment, servo, heard = rig(realtime=False)
    PLAN.update({10: ask("activate", "rig.servo", "again"), 20: ask("cleanup", "rig.servo", "too-soon")})
    deployment.start(until=0.4)
    answers = by_id(heard)
    assert answers["again"].status == "refused"
    assert "it is active" in answers["again"].text and "deactivate" in answers["again"].text
    assert answers["too-soon"].status == "refused"
    assert answers["again"].header.meta["state"] == "active"  # unchanged, as `lk lifecycle set` reports a refusal
    assert len(servo.state.stamps) > 30  # never paused


def test_an_unknown_component_is_refused_naming_the_paths():
    deployment, servo, heard = rig(realtime=False)
    PLAN.update({10: ask("deactivate", "rig.nobody", "who")})
    deployment.start(until=0.3)
    answer = by_id(heard)["who"]
    assert answer.status == "refused" and "rig.nobody" in answer.text and "rig.servo" in answer.text


def test_one_request_gets_one_answer_even_when_sent_again():
    """A sender that repeats the same request (same id) is answered once: the id is the request, not the frame."""
    deployment, servo, heard = rig(realtime=False)
    pause = ask("deactivate", "rig.servo", "pause-once")
    PLAN.update({tick: pause for tick in (10, 11, 12, 15)})
    deployment.start(until=0.4)
    assert [response.request_id for response in heard.state.responses] == ["pause-once"]
    assert servo.state.hooks.count("deactivate") == 1


# ---------------------------------------------------------------- managers (Nav2 lifecycle_manager), real time


def test_a_manager_verb_runs_the_deployments_own_manager():
    deployment, servo, heard = rig(realtime=True)
    deployment.lifecycle.manager("motion", [servo])
    deployment.start()
    try:
        PLAN["next"] = ask("pause", "motion", "m-pause", kind="manager")
        wait_for(lambda: "m-pause" in by_id(heard), what="the pause answer")
        answer = by_id(heard)["m-pause"]
        assert answer.status == "done", answer.text
        assert answer.header.meta["state.rig.servo"] == "inactive"
        assert deployment.lifecycle.state(servo) == "inactive"

        PLAN["next"] = ask("reset", "motion", "m-reset", kind="manager")
        wait_for(lambda: "m-reset" in by_id(heard), what="the reset answer")
        assert deployment.lifecycle.state(servo) == "unconfigured"

        PLAN["next"] = ask("startup", "motion", "m-startup", kind="manager")
        wait_for(lambda: "m-startup" in by_id(heard), what="the startup answer")
        answer = by_id(heard)["m-startup"]
        assert answer.status == "done", answer.text
        assert answer.header.meta["state.rig.servo"] == "active"
        assert servo.state.hooks.count("configure") == 2
    finally:
        deployment.stop()


def test_an_unknown_manager_is_refused_naming_the_known_ones():
    deployment, servo, heard = rig(realtime=True)
    deployment.lifecycle.manager("motion", [servo])
    deployment.start()
    try:
        PLAN["next"] = ask("pause", "vision", "nobody", kind="manager")
        wait_for(lambda: "nobody" in by_id(heard), what="the refusal")
        answer = by_id(heard)["nobody"]
        assert answer.status == "refused" and "vision" in answer.text and "motion" in answer.text
    finally:
        deployment.stop()


# ---------------------------------------------------------------- outside a deployment


def test_called_as_plain_python_it_refuses_there_is_no_running_deployment():
    answer = LifecycleBridge().update(lifecycle_request=ask("deactivate", "rig.servo", "eager")).lifecycle_response
    assert answer.status == "refused" and answer.request_id == "eager"
    assert "deployment" in answer.text
