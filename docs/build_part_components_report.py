"""Build reports/part-components-2026-12-10.html: robot_components, read off the code.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        /home/bam/robot_components/.venv/bin/python /home/bam/robot_components/docs/build_part_components_report.py \
        [--out PATH] [--tests FILE]

Everything shown is read from the code at build time: the class diagram (PartComponent -> its subclasses -> the
driver Protocol each reaches -> the drivers that satisfy it, by `isinstance`), the port table (`cls._lk_ports`), and
the "API at a glance" output (the snippet is run in a fresh `python -I` and its stdout pasted). Twins only.
"""

from __future__ import annotations

import argparse
import html
import os
import pathlib
import subprocess
import sys

from pygments import highlight
from pygments.formatters import HtmlFormatter
from pygments.lexers import PythonLexer

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
REPO = pathlib.Path(__file__).resolve().parents[1]
HOME = pathlib.Path.home()
for driver in ("driver_moteus", "driver_realsense", "driver_obsbot"):
    source = HOME / driver / "src"
    if source.is_dir() and str(source) not in sys.path:
        sys.path.append(str(source))

from like_keras.component import type_name

import robot_components as rc
from robot_components.driver_protocols import DRIVER_CALLS, CameraDriver, ServoDriver

FACILITY = ("log", "health", "metrics")
OUT = REPO / "reports" / "part-components-2026-12-10.html"

API = '''import numpy as np
from robot_msgs.control import ServoCommand
from robot_msgs.interaction import CommandRequest
from robot_msgs.std import Header
from robot_components import ServoComponent, STANDARD_OUTPUTS
from robot_models.interfaces import IdealServo

servo = ServoComponent(driver=IdealServo("hinge"))

command = ServoCommand(name=("hinge",), position=np.array([0.05]))
out = servo.update(set_state=command)
print(STANDARD_OUTPUTS)
print(out.current_state.position, out.status, out.diagnostics.level)

ask = CommandRequest(header=Header(), request_id="r1", source="me",
                     text="get config", verb="get_config")
out = servo.update(request=ask)
print(out.response.status, out.current_config.max_effort)
'''

WRITE_YOUR_OWN = '''import like_keras as lk
from robot_components import PartComponent


class BeltComponent(PartComponent):
    """Hand wiring: a component you write, still on the standard ports."""

    protocol = BeltDriver                       # a Protocol of your own, plain Python
    set_state = lk.In("control/ServoCommand", optional=True)
    current_state = lk.Out("control/ServoState")

    def act(self, inputs):
        if inputs["set_state"] is not None:
            self.driver.command(inputs["set_state"])

    def observe(self, reading, inputs, publish, *, changed):
        return {"current_state": reading}, None    # (outputs, diagnostic finding)
'''


def software_source() -> str:
    import ast

    tests = (REPO / "tests" / "test_part_components.py").read_text()
    node = next(n for n in ast.parse(tests).body if isinstance(n, ast.ClassDef) and n.name == "Planner")
    return ast.get_source_segment(tests, node)


SOFTWARE = software_source()


def hero() -> str:
    """The gallery example's real output (examples/plot_01_servo_component.py), run now and inlined."""
    import base64
    import io
    import runpy

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.show = lambda *a, **k: None
    runpy.run_path(str(REPO / "examples" / "plot_01_servo_component.py"), run_name="__main__")
    buffer = io.BytesIO()
    plt.gcf().savefig(buffer, format="png", dpi=110)
    plt.close("all")
    return "data:image/png;base64," + base64.b64encode(buffer.getvalue()).decode()


def code(source: str) -> str:
    return highlight(source, PythonLexer(), HtmlFormatter(nowrap=True))


def run_api() -> str:
    done = subprocess.run([sys.executable, "-I", "-c", API], capture_output=True, text=True, timeout=120, check=False)
    if done.returncode:
        raise SystemExit(f"the API snippet does not run as shown:\n{done.stderr}")
    return done.stdout


def drivers() -> list[tuple[str, object]]:
    """Every driver this machine can build as a twin, by name."""
    from robot_models.interfaces import GenericCamera, IdealCamera, IdealServo

    found: list[tuple[str, object]] = [("IdealServo (GenericServo)", IdealServo("hinge")),
                                       ("IdealCamera (GenericCamera)", IdealCamera("front", "rgbd"))]
    assert isinstance(found[1][1], GenericCamera)
    try:
        from driver_moteus import MoteusConfig
        from driver_moteus.part import MoteusServoPart

        found.append(("driver_moteus MoteusServoPart", MoteusServoPart("hinge", MoteusConfig())))
    except Exception as error:  # noqa: BLE001  WHY: a missing driver checkout drops its box, never the report
        print("driver_moteus:", error)
    try:
        from driver_realsense import FirmwareTwin
        from driver_realsense.part import RealSenseCameraPart

        found.append(("driver_realsense RealSenseCameraPart", RealSenseCameraPart("front", FirmwareTwin())))
    except Exception as error:  # noqa: BLE001
        print("driver_realsense:", error)
    try:
        from driver_obsbot.spec import twin_part

        part = twin_part()
        found.append((f"driver_obsbot {type(part).__name__}", part))
    except Exception as error:  # noqa: BLE001
        print("driver_obsbot:", error)
    return found


def ports(cls: type) -> list[tuple[str, bool, str]]:
    return [(name, port.output, type_name(port.type)) for name, port in cls._lk_ports.items() if name not in FACILITY]


def box(x: float, y: float, w: float, title: str, lines: list[str], kind: str) -> tuple[str, float]:
    h = 30 + 16 * len(lines)
    rows = "".join(f'<text x="{x + 10}" y="{y + 42 + 16 * i}" class="row">{html.escape(line)}</text>'
                   for i, line in enumerate(lines))
    return (f'<g class="{kind}"><rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8"/>'
            f'<text x="{x + 10}" y="{y + 20}" class="title">{html.escape(title)}</text>{rows}</g>'), h


def arrow(x1: float, y1: float, x2: float, y2: float, label: str = "") -> str:
    mid = f'<text x="{(x1 + x2) / 2}" y="{(y1 + y2) / 2 - 4}" class="edge" text-anchor="middle">{label}</text>'
    return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" marker-end="url(#head)"/>' + (mid if label else "")


def diagram(made: list[tuple[str, object]]) -> str:
    """Base -> subclasses -> protocols -> drivers, every box and edge read from the code."""
    parts, edges = [], []
    col = [20, 300, 640, 930]
    width = [240, 300, 250, 270]
    base_lines = [f"{'in ' if not out else 'out'}  {name}" for name, out, _ in ports(rc.RobotComponent)]
    base_lines += ["out  log, health, metrics (lk)", "     health <- diagnostics"]
    svg, robot_h = box(col[0], 20, width[0], f"RobotComponent({rc.RobotComponent.__mro__[1].__name__})", base_lines,
                       "base")
    parts.append(svg)
    part_y = 20 + robot_h + 50
    part_lines = ["+ driver= (checked against", "  its Protocol at activate)", "hooks -> driver calls:",
                  "  read_config  -> settings()", "  apply_config -> configure()", "  read_status  -> status()",
                  "  run_utility  -> run()", "  step         -> read()"]
    svg, base_h = box(col[0], part_y, width[0], f"PartComponent({rc.PartComponent.__mro__[1].__name__})",
                      part_lines, "base")
    parts.append(svg)
    edges.append(arrow(col[0] + width[0] / 2, part_y, col[0] + width[0] / 2, 20 + robot_h, ""))
    y, sub_mid = 20.0, {}
    for cls in (rc.ServoComponent, rc.CameraComponent, rc.RgbdCameraComponent):
        own = [f"{'out' if out else 'in '}  {name}: {kind}" for name, out, kind in ports(cls)
               if name in ("set_state", "current_state", "current_config", "camera_info", "depth")]
        parent = cls.__mro__[1].__name__
        svg, h = box(col[1], y, width[1], f"{cls.__name__}({parent})", own, "sub")
        parts.append(svg)
        sub_mid[cls] = y + h / 2
        if parent == "PartComponent":
            edges.append(arrow(col[1], y + h / 2, col[0] + width[0], part_y + base_h / 2, ""))
        else:
            edges.append(arrow(col[1], y + 10, col[1] - 10, y - 14, ""))
        y += h + 24
    proto_mid, py = {}, 60.0
    for proto in (ServoDriver, CameraDriver):
        svg, h = box(col[2], py, width[2], f"{proto.__name__} (Protocol)", list(DRIVER_CALLS[proto]), "proto")
        parts.append(svg)
        proto_mid[proto] = py + h / 2
        py += h + 60
    for cls, mid in sub_mid.items():
        edges.append(arrow(col[1] + width[1], mid, col[2], proto_mid[cls.protocol], "driver="))
    dy = 20.0
    for name, driver in made:
        proto = ServoDriver if isinstance(driver, ServoDriver) else CameraDriver if isinstance(driver, CameraDriver) \
            else None
        svg, h = box(col[3], dy, width[3], name, [f"isinstance(..., {proto.__name__ if proto else 'none'})"],
                     "driver")
        parts.append(svg)
        if proto is not None:
            edges.append(arrow(col[3], dy + h / 2, col[2] + width[2], proto_mid[proto], "conforms"))
        dy += h + 18
    height = max(y, py, dy, part_y + base_h) + 20
    return (f'<svg viewBox="0 0 1220 {height:.0f}" class="diagram" role="img" aria-label="class diagram">'
            '<defs><marker id="head" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
            'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="headfill"/></marker></defs>'
            + "".join(edges) + "".join(parts) + "</svg>")


def port_table() -> str:
    classes = (rc.ServoComponent, rc.CameraComponent, rc.RgbdCameraComponent)
    names = []
    for cls in classes:
        names += [name for name, _, _ in ports(cls) if name not in names]
    head = "".join(f"<th>{cls.__name__}</th>" for cls in classes)
    rows = []
    for name in names:
        standard = name in rc.STANDARD_INPUTS + rc.STANDARD_OUTPUTS + rc.ACTUATOR_INPUTS
        cells = []
        for cls in classes:
            port = cls._lk_ports.get(name)
            cells.append(f"<td><code>{html.escape(type_name(port.type))}</code></td>" if port else "<td class=na>—</td>")
        direction = "out" if (rc.ServoComponent._lk_ports.get(name) or rc.RgbdCameraComponent._lk_ports[name]).output \
            else "in"
        rows.append(f"<tr class={'std' if standard else 'own'}><td>{direction}</td><td><code>{name}</code>"
                    f"{'' if standard else ' <small>(type’s own)</small>'}</td>{''.join(cells)}</tr>")
    return f"<table><tr><th></th><th>port</th>{head}</tr>{''.join(rows)}</table>"


CALLERS = [
    ("like_keras src/like_keras/part_types.py, tests/test_part_type_components.py, docs/build_part_type_components_report.py",
     "ServoComponent, CameraComponent, RgbdCameraComponent, ServoDriver, CameraDriver", "DELETED in like_keras lane/domain-free; they live here now"),
    ("like_keras tests/test_catalogue.py", "ROBOT_ADAPTER lists part_types.py", "UPDATED: part_types.py dropped; new never-imports-robot_models/driver_* check"),
    ("like_keras reports/part-type-components-2026-12-10.html", "the A71 report", "UPDATED: now a redirect to this report"),
    ("like_keras examples/pendulum_bringup, examples/hw_parts, tests/test_part_components.py, test_part_cli.py", "like_keras.part (part_component, hardware)", "unchanged: part.py stays until A75"),
    ("driver_moteus / driver_realsense / driver_obsbot D3 examples and tests", "like_keras.part.part_component, PartTree", "unchanged (peer lane): nothing they import moved"),
    ("sim2real hardware/{conformance,remote}.py, hwi/backends.py", "like_keras.hardware_interface", "unchanged module"),
    ("robot_diagnostics examples/part_diagnostics.py", "part_component(servo)", "unchanged"),
]


def callers_table() -> str:
    rows = "".join(f"<tr><td><code>{html.escape(a)}</code></td><td><code>{html.escape(b)}</code></td>"
                   f"<td>{html.escape(c)}</td></tr>" for a, b, c in CALLERS)
    return f"<table><tr><th>caller</th><th>uses</th><th>this change</th></tr>{rows}</table>"


CSS = """
:root{--bg:#fbfaf7;--fg:#1d1d1f;--muted:#6b6b70;--card:#fff;--line:#d9d6cf;--accent:#2a6f97;--base:#e8f1f7;
--sub:#eef6ea;--proto:#fbf1e1;--driver:#f3eef8;--code:#f5f3ee}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#17181a;--fg:#e9e7e2;--muted:#a3a19b;
--card:#202124;--line:#3a3a3e;--accent:#7cb8dc;--base:#1f2d37;--sub:#22301f;--proto:#35291a;--driver:#2b2433;
--code:#232326}}
:root[data-theme="dark"]{--bg:#17181a;--fg:#e9e7e2;--muted:#a3a19b;--card:#202124;--line:#3a3a3e;--accent:#7cb8dc;
--base:#1f2d37;--sub:#22301f;--proto:#35291a;--driver:#2b2433;--code:#232326}
body{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0;padding:24px 16px}
main{max-width:1240px;margin:0 auto}h1{font-size:1.6rem;margin:.2em 0}h2{margin-top:2em;font-size:1.2rem}
.verdict{background:var(--card);border-left:4px solid var(--accent);padding:12px 16px;border-radius:6px}
pre{background:var(--code);padding:12px 14px;border-radius:6px;overflow-x:auto;font-size:13px;line-height:1.45}
pre.out{color:var(--muted)}table{border-collapse:collapse;width:100%;font-size:13px;margin:8px 0;display:block;
overflow-x:auto}th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}
tr.own td{color:var(--muted)}td.na{color:var(--muted)}code{font-size:12.5px}
.diagram{width:100%;height:auto;background:var(--card);border:1px solid var(--line);border-radius:8px}
.diagram rect{stroke:var(--line);stroke-width:1}.base rect{fill:var(--base)}.sub rect{fill:var(--sub)}
.proto rect{fill:var(--proto)}.driver rect{fill:var(--driver)}.diagram text{fill:var(--fg)}
.diagram .title{font:600 13px system-ui}.diagram .row{font:11.5px ui-monospace,monospace}
.diagram .edge{font:11px system-ui;fill:var(--muted)}.diagram line{stroke:var(--muted);stroke-width:1.2}
.headfill{fill:var(--muted)}ul{padding-left:1.2em}li{margin:.25em 0}
"""


def build(out: pathlib.Path, tests: str) -> None:
    made = drivers()
    api_out = run_api()
    pyg = HtmlFormatter(style="friendly").get_style_defs("pre")
    body = f"""
<h1>Robot components live in robot_components</h1>
<p class="verdict"><b>RobotComponent(lk.Component) is the base of every component of the robotic system, hardware or
software; PartComponent adds the driver; ServoComponent, CameraComponent and RgbdCameraComponent moved out of
like_keras onto it, in a new package <code>robot_components</code> (robot_msgs + like_keras only).</b>
<code>/home/bam/robot_components</code> (local, no remote yet) and <code>like_keras lane/domain-free</code> (pushed, not
merged). robot_models gets nothing. <code>like_keras.part</code> / <code>hardware_interface</code> stay in like_keras
until A75.</p>

<p><img src="{hero()}" alt="ServoComponent: position converging to a 30 degree target; diagnostics and health go to warn when the driver reports 95 C" style="max-width:640px;width:100%"></p>
<p>The gallery example, run while this page was built: a plain-Python driver (no like_keras import) inside a
ServoComponent. Position follows <code>set_state</code>; at step 25 the driver reports 95 °C, the component's own
<code>servo_finding</code> says <code>warn OverTemperature</code>, and lk's <code>health</code> follows it.</p>

<h2>API at a glance</h2>
<pre>{code(API)}</pre>
<p>Its output, run as shown in a fresh <code>python -I</code> at build time:</p>
<pre class="out">{html.escape(api_out)}</pre>

<h2>Class diagram (read from the code)</h2>
<p>Every box is a class; the drivers' arrows are <code>isinstance(driver, Protocol)</code> evaluated at build time
on the twins. A component reaches its driver only through the Protocol's calls (a test records every attribute it
touches).</p>
{diagram(made)}

<h2>The standard ports</h2>
<p>Zach: <i>"get/set state, get/set config, out logs, dx, status, state, config"</i>; <i>"all the components in the
system wether hardware or software kinda look the same from the outside"</i>. Same names on every robot component,
only the message type differs. <code>state</code> / <code>config</code> are lk.Component's own members
(<code>self.state</code>, <code>self.config</code>), so the ports say <code>current_</code>, the counterpart of
<code>set_</code>. <code>health</code> is set from <code>diagnostics</code> in one place every step (two tests, both
red when that line is removed), so a system-wide health walk never reads a failing component as ok. Gets go through
<code>request</code>: <code>{", ".join(rc.GETS)}</code>; any other verb is a utility (<code>driver.run</code>).</p>
{port_table()}

<h2>A software component, same outside</h2>
<p>From <code>tests/test_part_components.py</code> (a planner: no driver, the standard ports; it runs there):</p>
<pre>{code(SOFTWARE)}</pre>

<h2>Hand wiring stays possible</h2>
<p>No back doors in the stock components: a driver that offers more than its Protocol is reached by a component you
write. Sketch (BeltDriver is yours):</p>
<pre>{code(WRITE_YOUR_OWN)}</pre>

<h2>Dependencies</h2>
<ul>
<li><code>robot_components</code> runtime: robot_msgs + like_keras, nothing else (<code>tests/test_import_direction.py</code>
walks every module; a planted robot_models / numpy / like_keras-in-the-protocols import goes red).</li>
<li><code>robot_components.driver_protocols</code>: stdlib + robot_msgs; a process where <code>import like_keras</code>
raises still loads it (tested), so drivers name it without the component layer.</li>
<li>robot_models and the drivers are test-only here (reference drivers, the conformance suite, the moteus and RealSense
twins).</li>
<li>like_keras → nothing of robot_models or driver_* except <code>part.py</code>'s two pre-existing lazy lookups,
pinned as the one exception until A75: <code>tests/test_catalogue.py</code> walks every module (lazy imports and
<code>import_module</code> strings included), three planted violations go red.</li>
</ul>

<h2>Callers, and what this change did to each</h2>
{callers_table()}

<h2>Next (A75, another lane)</h2>
<ul>
<li>like_keras's bare <code>Component</code> stops declaring <code>log</code> / <code>health</code> /
<code>metrics</code>; <code>RobotComponent</code> then declares them itself under robotics names (diagnostics, dx).</li>
<li><code>like_keras.part</code> and <code>hardware_interface</code> (and their lazy robot_models lookups) leave like_keras;
the callers above move with them.</li>
</ul>

<h2>Tests</h2>
<pre class="out">{html.escape(tests)}</pre>
<p>Decision record: <code>docs/peps/0002-robot-components.md</code>; like_keras CONTRACT §15 A73 supersedes A71.</p>
"""
    page = (f"<!doctype html><html lang=en><head><meta charset=utf-8><meta name=viewport "
            f"content='width=device-width,initial-scale=1'><title>Robot Components</title><style>{CSS}{pyg}</style>"
            f"</head><body><main>{body}</main></body></html>")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(page, encoding="utf-8")
    print(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=pathlib.Path, default=OUT)
    parser.add_argument("--tests", type=pathlib.Path)
    args = parser.parse_args()
    build(args.out, args.tests.read_text() if args.tests else "(not given)")
