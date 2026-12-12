"""
02 · Pause a servo by sending a message (LifecycleBridge)
=========================================================

A scripted sender, standing in for a behaviour-tree leaf, asks for lifecycle transitions by message
(robot_msgs `std/LifecycleRequest`). The `LifecycleBridge` applies each through like_keras A88's own verbs
(`deployment.lifecycle.set`) and answers on `interaction/UserResponse`, matched by `request_id` (PEP 0010). The servo
is not stepped while it is inactive. Lockstep, 100 Hz, 0.6 s of logical time: the same run every time.
"""

import dataclasses

import like_keras as lk
import matplotlib.pyplot as plt
from robot_msgs.std import Header, LifecycleRequest, LifecycleTransition

from robot_components import LifecycleBridge


def ask(transition, request_id):
    return LifecycleRequest(header=Header(0.0), request_id=request_id, source="pick_tree", text=f"{transition} servo",
                            target="cell.servo", verb=transition)


PLAN = {10: ask(LifecycleTransition.DEACTIVATE, "pause-1"), 30: ask(LifecycleTransition.ACTIVATE, "resume-1"),
        45: ask(LifecycleTransition.ACTIVATE, "resume-again")}  # the last one is an illegal edge: already active


class Sender(lk.Component):
    """The tree leaf's stand-in: sends PLAN's request at its tick."""

    request = lk.Out("std/LifecycleRequest")

    def forward(self):
        return PLAN.get(round(self.now() * 100))


class Servo(lk.Component):
    """Servo-like: notes each step it is given."""

    position = lk.Out(float)

    @dataclasses.dataclass
    class State:
        stamps: list = dataclasses.field(default_factory=list)

    def forward(self):
        self.state.stamps.append(self.now())
        return 0.0


class Answers(lk.Component):
    """Every answer the bridge sends."""

    response = lk.In("interaction/UserResponse", fresh=True, optional=True)

    @dataclasses.dataclass
    class State:
        heard: list = dataclasses.field(default_factory=list)

    def forward(self, response=None):
        if response is not None:
            self.state.heard.append((self.now(), response))


cell = lk.System("cell")
sender = cell.add(Sender(), "sender")
bridge = cell.add(LifecycleBridge(), "bridge", lifecycle_request=sender.request)
servo = cell.add(Servo(), "servo")
answers = cell.add(Answers(), "answers", response=bridge.lifecycle_response)
deployment = lk.Deployment(cell, realtime=False)
deployment.place(sender, bridge, answers, hz=100.0)
deployment.place(servo, hz=100.0)
deployment.start(until=0.6)

for at, response in answers.state.heard:
    print(f"t={at:.2f} s  {response.request_id:<13} {response.status:<8} {response.text}")

stamps = servo.state.stamps
figure, axis = plt.subplots(figsize=(6.4, 2.6))
axis.eventplot([stamps], colors="#1f77b4", lineoffsets=0.5, linelengths=0.6)
for at, response in answers.state.heard:
    color = "#2ca02c" if response.status == "done" else "#d62728"
    axis.axvline(at, color=color, linestyle="--")
    axis.text(at + 0.004, 1.12, f"{response.request_id}\n{response.status}", fontsize=8, color=color, va="center")
for tick, request in PLAN.items():
    axis.annotate(request.verb, (tick / 100, 0.0), fontsize=8, color="#555", ha="center", va="top")
axis.set_ylim(-0.25, 1.35)
axis.set_yticks([])
axis.set_xlabel("logical time (s)", fontsize=11)
axis.set_title("servo steps (blue) while a sender pauses and resumes it through the bridge", fontsize=10)
figure.tight_layout()
plt.show()
