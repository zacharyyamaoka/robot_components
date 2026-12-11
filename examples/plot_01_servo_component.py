"""
01 · A servo driver on the standard robot ports
================================================

A plain-Python servo driver (no like_keras import) inside a `ServoComponent`: step it toward a target, then heat it
past the over-temperature rule. The top plot is `current_state.position`; the bottom is the `diagnostics` level the
component computed from the driver's state, and lk's `health`, which follows it.
"""

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoCommand, ServoSettings, ServoState
from robot_msgs.std import Header

from robot_components import ServoComponent


class FirstOrderServo:
    """A servo driver in ordinary Python: it has ServoDriver's calls and knows nothing about components."""

    def __init__(self, name):
        self.name, self.position, self.target, self.temperature, self.stamp = name, 0.0, 0.0, 30.0, 0.0

    def read(self):
        self.stamp += 0.01
        velocity = (self.target - self.position) * 0.2 / 0.01
        self.position += velocity * 0.01
        return ServoState(name=(self.name,), position=np.array([self.position]), velocity=np.array([velocity]),
                          effort=np.array([0.1]), temperature=np.array([self.temperature]), fault=np.array([0]),
                          header=Header(stamp=self.stamp))

    def command(self, command):
        self.target = float(command.position[0])

    def status(self):
        return "operational"

    def settings(self):
        return ServoSettings(max_effort=2.0, max_velocity=50.0, watchdog_timeout=0.1)

    def configure(self, changes):
        return self.settings()

    def utilities(self):
        return ()

    def run(self, name, *, dry_run=False):
        raise KeyError(name)


driver = FirstOrderServo("hinge")
servo = ServoComponent(driver=driver)
command = ServoCommand(name=("hinge",), position=np.array([np.radians(30.0)]))  # robot_msgs is SI; shown in degrees

positions, levels, healths = [], [], []
for step in range(40):
    driver.temperature = 30.0 if step < 25 else 95.0  # the motor overheats at step 25
    out = servo.update(set_state=command)
    positions.append(float(np.degrees(out.current_state.position[0])))
    levels.append(out.diagnostics.level)
    healths.append(servo._lk.own[0])  # lk's health facility, as a system-wide health walk reads it
print(f"position {positions[-1]:.1f} deg, diagnostics {levels[-1]} {out.diagnostics.code}, health {healths[-1]}")

rank = {"ok": 0, "warn": 1, "error": 2}
figure, (top, bottom) = plt.subplots(2, 1, figsize=(6.4, 4), sharex=True, height_ratios=(2, 1))
top.plot(positions, color="#1f77b4", linewidth=2.5, label="current_state.position")
top.axhline(30.0, color="#999", linestyle="--", label="set_state target")
top.set_ylabel("degrees", fontsize=12)
top.legend(fontsize=10, loc="lower right")
bottom.step(range(40), [rank[level] for level in levels], where="post", color="#d62728", linewidth=2.5,
            label="diagnostics.level")
bottom.step(range(40), [rank.get(level, 0) for level in healths], where="post", color="#ff7f0e", linestyle=":",
            linewidth=2, label="health (follows diagnostics)")
bottom.set_yticks([0, 1, 2], ["ok", "warn", "error"], fontsize=11)
bottom.set_xlabel("step", fontsize=12)
bottom.legend(fontsize=9, loc="upper left")
figure.suptitle("ServoComponent: state and diagnostics from a plain driver", fontsize=13)
figure.tight_layout()
plt.show()
