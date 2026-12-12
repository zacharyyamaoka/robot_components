"""LifecycleBridge on like_keras's closed A88 gaps (PEP 0010, "What like_keras is missing" 1-3): it reaches the
deployment's lifecycle through the public `self._lk.live.lifecycle`, runs a manager verb inside its own step (like_keras
lands it whole at that step's boundary), so under lockstep the answer comes at the same step every run, and a
refusal at the boundary is answered with its reason (`lifecycle.refusal`), not a pointer to the log.

Written before the bridge change (lane bridge-public-route, 2026-12-12) and not edited after.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
import pytest
from robot_msgs.std import Header, LifecycleRequest

from robot_components import LifecycleBridge, lifecycle_bridge

PLAN: dict = {}
FAIL: set = set()


@pytest.fixture(autouse=True)
def _clean():
    PLAN.clear()
    FAIL.clear()


def ask(verb: str, target: str, request_id: str, kind: str = "component") -> LifecycleRequest:
    return LifecycleRequest(header=Header(0.0), request_id=request_id, source="test_tree", text=f"{verb} {target}",
                            kind=kind, target=target, verb=verb)


class Sender(lk.Component):
    request = lk.Out("std/LifecycleRequest")

    def forward(self):
        tick = round(self.now() * 100)
        action = PLAN.pop(tick, None)
        if callable(action):
            action()
            return None
        return action


class Servo(lk.Component):
    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        hooks: list = dataclasses.field(default_factory=list)

    def _hook(self, name: str) -> None:
        self.state.hooks.append(name)
        if name in FAIL:
            raise OSError(f"{self._lk.name}.{name}: the device is unplugged")

    def configure(self) -> None:
        self._hook("configure")

    def activate(self) -> None:
        self._hook("activate")

    def deactivate(self) -> None:
        self._hook("deactivate")

    def cleanup(self) -> None:
        self._hook("cleanup")

    def forward(self):
        return len(self.state.hooks)


class Heard(lk.Component):
    response = lk.In("interaction/UserResponse", fresh=True, optional=True)

    @dataclasses.dataclass
    class State:
        responses: list = dataclasses.field(default_factory=list)

    def forward(self, response=None):
        if response is not None:
            self.state.responses.append((round(self.now(), 3), response))


def rig():
    system = lk.System("rig")
    sender = system.add(Sender(), "sender")
    bridge = system.add(LifecycleBridge(), "bridge", lifecycle_request=sender.request)
    first = system.add(Servo(), "first")
    second = system.add(Servo(), "second")
    heard = system.add(Heard(), "heard", response=bridge.lifecycle_response)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(sender, bridge, heard, hz=100.0)
    deployment.place(first, hz=100.0)
    deployment.place(second, hz=100.0)
    deployment.lifecycle.manager("motion", [first, second])
    return deployment, first, second, heard


def answers(heard) -> dict:
    return {response.request_id: (stamp, response) for stamp, response in heard.state.responses}


def test_lifecycle_of_uses_the_public_route():
    deployment, first, second, heard = rig()
    assert lifecycle_bridge.lifecycle_of(first) is None  # not running
    seen = {}
    PLAN[5] = lambda: seen.update(lifecycle=lifecycle_bridge.lifecycle_of(first))
    deployment.start(until=0.1)
    assert seen["lifecycle"] is deployment.lifecycle
    source = lifecycle_bridge.lifecycle_of.__code__.co_names
    assert "_deployment" not in source, "the private seam is gone"


def test_a_manager_verb_under_lockstep_is_answered_at_the_same_step_every_run():
    runs = []
    for _ in range(3):
        PLAN.clear()
        deployment, first, second, heard = rig()
        PLAN.update({10: ask("reset", "motion", "m-reset", kind="manager"),
                     20: ask("startup", "motion", "m-startup", kind="manager")})
        deployment.start(until=0.4)
        got = answers(heard)
        assert got["m-reset"][1].status == "done", got["m-reset"][1].text
        assert got["m-reset"][1].header.meta["state.rig.first"] == "unconfigured"
        assert got["m-startup"][1].status == "done", got["m-startup"][1].text
        assert got["m-startup"][1].header.meta["state.rig.second"] == "active"
        assert first.state.hooks == ["configure", "activate", "deactivate", "cleanup", "configure", "activate",
                                     "deactivate", "cleanup"], first.state.hooks
        runs.append({key: stamp for key, (stamp, _) in got.items()})
    assert runs[0] == runs[1] == runs[2], runs


def test_a_failing_manager_verb_is_refused_with_the_hooks_reason():
    deployment, first, second, heard = rig()
    PLAN.update({10: ask("reset", "motion", "m-reset", kind="manager"), 15: lambda: FAIL.add("configure"),
                 20: ask("startup", "motion", "m-startup", kind="manager")})
    deployment.start(until=0.4)
    stamp, answer = answers(heard)["m-startup"]
    assert answer.status == "refused" and "the device is unplugged" in answer.text, answer.text
    assert answer.header.meta["state.rig.first"] == "unconfigured"


def test_a_component_refused_at_the_boundary_is_answered_with_its_reason():
    deployment, first, second, heard = rig()
    PLAN.update({10: ask("deactivate", "rig.first", "pause"), 15: lambda: FAIL.add("activate"),
                 20: ask("activate", "rig.first", "resume")})
    deployment.start(until=0.4)
    got = answers(heard)
    assert got["pause"][1].status == "done"
    answer = got["resume"][1]
    assert answer.status == "refused" and "the device is unplugged" in answer.text, answer.text
    assert answer.header.meta["state"] == "inactive"
