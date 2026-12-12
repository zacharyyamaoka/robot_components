# Prior art: the cell has been drawn before

**`RobotComponent` is not a new idea.** It is the same drawing that software architecture, robot software and
industrial automation have each made, independently, for sixty years. Each one has a pure core that decides, a boundary
of typed ports that is the only way in or out, and between the two a shell that holds state and config and runs a
lifecycle. What we took from each, and what we did differently, is below.

The closest single ancestor is the **SmartSoft component** that Christian Schlegel showed for RobMoSys in 2019. Every
box on his slide has a counterpart in this package:

![Schlegel's SmartSoft software component redrawn: system ports state, dynamic wiring, parameter and monitoring on the left; a component lifecycle (Init, Alive, FatalError, Shutdown), run-time configuration and monitoring inside a generated shell; a yellow user-space region holding the functional library; service ports query, push, send and event on the right; an execution container over middleware and OS. Each part is tagged in teal with its robot_components counterpart](../assets/cell/smartsoft-component-mapped.svg)

| SmartSoft (Schlegel 2019) | robot_components | Same or different |
|---|---|---|
| Functional library inside user-space code | the nucleus: `my_function()`, a part's `step` / `observe` | same: the supplier's code knows nothing about ports |
| Component lifecycle: Init → Alive (user modes inside) → FatalError → Shutdown | like_keras A88's lifecycle (ROS 2 managed: unconfigured → inactive → active → finalized), with the type's SCXML machine inside it; published as `lifecycle`, `mode` and `activity` (PEP 0010) | same shape: an outer lifecycle with user modes inside Alive. Ours splits the three levels into three ports |
| `parameter` port + run-time configuration | `set_config` → `current_config` | same; one message where `None` leaves a field alone (PEP 0006), judged by like_keras's config rules (PEP 0012) |
| `monitoring` port | `diagnostics` (robot_diagnostics specs as data) + like_keras `health` | same role; ours is a pure function over a plain-data window |
| `state` port: the system sets the component's mode | `control` in; lifecycle transitions through `LifecycleBridge`'s `lifecycle_request` | same idea, split: `control` enables or disables, and the bridge only calls like_keras's lifecycle verbs |
| `dynamic wiring` port | none: wiring lives outside, in the like_keras `System` | **different.** A component never knows who it talks to |
| Service ports: query, push, send, event | `request` / `response`, Out ports, In ports | same four patterns; query is two ports today, see *What they have that we don't* |
| Execution container over middleware and OS | like_keras ticks the component; dora or in-process is picked at deployment | same: "early binding of semantics, late binding of technology" |
| Model-driven: the shell is generated from a model in the Eclipse SmartMDSD tool | the shell is a Python base class; the dataclasses are the model | **different.** See *Why this time* |

## Sixty years of the same drawing

![A timeline in three lanes from 1960 to 2026. Software architecture: Simon's stable subassemblies 1962, Parnas information hiding 1972, Hewitt actors 1973, Mills Cleanroom box structures 1987, Kay objects as cells 1993, Cockburn ports and adapters 2005, Palermo onion 2008, Bernhardt functional core imperative shell 2012, Martin clean architecture 2012, Elm and Redux reducers 2015, Ousterhout deep modules 2018. Robot software: Radestock and Eisenbach 4 Cs 1996, GenoM 1997, SmartSoft 1999, OROCOS RTT 2001, ROS 2007, BRICS 5Cs 2009, Drake 2016, RobMoSys 2017, ROS 2 lifecycle nodes 2018, ros2_control 2020, dora-rs 2023, Copper 2024, robot_components 2026. Industrial automation: IEC 61131-3 1993, AUTOSAR and EtherCAT 2003, IEC 61499 2005, OPC UA 2008](../assets/cell/lineage-timeline.svg)

### Software architecture: the core and the shell

- **Stable subassemblies.** Herbert Simon, *The Architecture of Complexity* (1962). His watchmaker who builds from
  stable sub-assemblies finishes, and the one who builds a watch in one piece never does. Complex systems that survive
  are hierarchies of nearly independent parts. This is the reason to have components at all.
- **Information hiding.** David Parnas, *On the Criteria to Be Used in Decomposing Systems into Modules* (1972).
  Draw a module boundary around each decision that is likely to change. Here, each driver hides its vendor SDK
  behind a protocol.
- **Actors.** Carl Hewitt (1973). Independent units that share no memory and only exchange messages. A like_keras
  port is a mailbox, and a component reacts to what arrives in it.
- **Black box, state box, clear box.** Harlan Mills et al., Cleanroom (IBM, 1980s). The same behaviour is specified
  three times: as a function of the input history, then as `(state, input) → (state, output)`, then as code. Pulling
  the hidden state out into the open changes nothing a caller can observe. Here, `state` and `config` are values passed
  in and handed back, which is why the core can be tested without a runtime.
- **Objects as cells.** Alan Kay, *The Early History of Smalltalk* (1993): objects are like biological cells, or
  computers on a network, that can only talk by sending messages. This page's metaphor, from its source.
- **Ports and adapters (hexagonal architecture).** Alistair Cockburn (2005). The application talks to the world
  only through ports, and each technology gets an adapter, with a test adapter beside the real one. Here, the driver
  protocol is the port, the driver is the adapter, and the twin is the test adapter.
- **Onion and clean architecture.** Jeffrey Palermo (2008), Robert C. Martin (2012). Rings, with every source
  dependency pointing inward. Here, `tests/test_import_direction.py` and robot_drivers' import test enforce it.
- **Functional core, imperative shell.** Gary Bernhardt, *Boundaries* (2012). Decisions in a pure core, I/O in a
  thin shell around it. The nucleus and the membrane.
- **Reducers.** The Elm architecture and Redux (mid-2010s): `update(message, model) → model`, the state box from
  Cleanroom in a form millions of UI programmers use daily.
- **Deep modules.** John Ousterhout, *A Philosophy of Software Design* (2018). A good module has a small interface
  in front of a lot of work. A component's standard ports are the same for every type, whatever is behind them.

### Robot software: the same cell, with a lifecycle

- **The four Cs.** Radestock and Eisenbach (1996) separated computation, communication, coordination and
  configuration as concerns in distributed systems. Herman Bruyninckx carried that into robotics.
- **GenoM.** LAAS-CNRS, Fleury, Herrb and Chatila (1997). Generated robot modules: the developer writes small pure
  functions ("codels"), and the generator builds the module around them, with its requests, its published data
  ("posters") and its execution tasks. The functional core and a generated shell, 30 years ago.
- **SmartSoft.** Christian Schlegel (1999 onward, Ulm). Components that talk only through a small, fixed set of
  communication patterns (send, query, push, event) and are configured through standard patterns (parameter, state,
  wiring, monitoring). The direct ancestor of the slide above.
- **OROCOS RTT.** Bruyninckx's group, KU Leuven (2001 onward). The `TaskContext`: data ports, properties
  (configuration), operations, and a standard lifecycle (PreOperational → Stopped → Running, with Exception and
  FatalError). The closest component model to ours in a shipping robot framework.
- **ROS.** Willow Garage (2007). Nodes, topics and typed messages made the boundary a convention everyone used. But
  a node names its own topics inside its code, so the wiring is inside the cell. We moved it outside.
- **BRICS and the 5Cs.** EU FP7, 2009 to 2013. Bruyninckx's Computation, Communication, Coordination, Configuration
  and Composition, used in [The cell](cell.md#the-5cs-on-the-drawing) to shade the sketch. Composition is the one
  that says a set of components is itself a component.
- **Drake.** MIT and Toyota Research Institute (2016 onward). Every `System` declares its ports, and its state
  lives in a separate `Context` that is passed in. A `Diagram` of systems is itself a `System`. It is the clearest
  working example of a state box in robotics code.
- **RobMoSys.** EU Horizon 2020, 2017 to 2021, with Schlegel as technical lead. It built SmartSoft and the 5Cs into a
  shared body of knowledge: architectural patterns, digital data sheets, and separate roles for the component
  supplier, the system builder and the behaviour developer. Its two lines we reuse most are "early binding of
  semantics, late binding of technology", and "not just another level of indirection, but levels of abstraction with
  a real benefit".
- **ROS 2 managed nodes.** A standard lifecycle (Unconfigured → Inactive → Active → Finalized), so a launch system
  can bring every node up the same way. like_keras A88 adopts it, and every part machine reads it first.
- **ros2_control.** (2020 onward). Hardware components (`SystemInterface`, `ActuatorInterface`, `SensorInterface`)
  sit behind a resource manager, and controllers never touch a device. That is the outer IO shell, separated in a
  widely used framework.
- **dora-rs** (2023) and **Copper** (2024). The dataflow graph is declared in one file outside the nodes, and nodes
  are wired at the end. Copper also schedules the graph at build time and records logs that replay deterministically.
  like_keras takes the outside wiring from both.

### Industrial automation: where the cell already ships

The pattern did ship, at scale, in industries that had to compose parts from many vendors.

- **IEC 61131-3 function blocks** (1993). The PLC block with typed inputs, outputs and internal state, used on
  factory floors everywhere.
- **IEC 61499 function blocks** (2005). The cell, standardised: event and data inputs, an Execution Control Chart
  (a state machine) that decides when to run, and algorithms that compute. It is Coordination separated from
  Computation, inside one block.
- **AUTOSAR** (2003 onward). Car ECUs are built from software components that have ports and "runnables", connected by
  a generated runtime environment. Components from different suppliers are composed by the carmaker, which is the
  RobMoSys separation of roles in daily use.
- **The EtherCAT state machine** (2003). Every device goes Init → Pre-Operational → Safe-Operational → Operational.
  Configuration happens before the outputs are live. Identity is checked per slot. Its process image (one frame per
  cycle, each device a slice of it, still shown as its own device) is the shape of `ServoBusComponent`: one component
  per CAN adapter, each servo a view of it (PEP 0011, like_keras A96).
- **OPC UA** (2008). Devices are typed objects with a standard nameplate and health, readable by any client.

## Why this time

If it has all been done, the question is what made it not stick in robotics, and what we do differently. RobMoSys
and SmartSoft reached industrial pilots and stayed mostly academic. That is the main lesson: **the abstraction was
never the bottleneck. Adoption was.** Zach's own note on the 2019 slides asked the same thing: "Do commercial robot
companies follow these guidelines?". The answer is yes in cars and on factory floors (AUTOSAR, IEC 61131 and 61499),
partly in ROS 2 (lifecycle nodes, ros2_control), and rarely in RobMoSys's own form.

What this package changes, on purpose:

- **Code first, not model first.** SmartSoft generates the shell from a model in an Eclipse tool. Here, the model
  is Python dataclasses and the shell is a base class, so a new component is an ordinary class in an ordinary repo
  ([Write your own component](../how-to/write-your-own-component.md)).
- **Wiring outside the cell.** Unlike ROS nodes and SmartSoft's `dynamic wiring` port, a component never names who
  it talks to. The like_keras `System` wires it.
- **The core runs without the runtime.** Like Drake's `Context` and Cleanroom's state box, `state` and `config` are
  passed in, so every decision can be tested with a plain function call.
- **The ladder is the data sheet.** RobMoSys's digital data sheet describes what a component does from the outside.
  Here, the [component ladder](../reference/ladder.md) proves each rung by test (wraps → ports → RobotDx).

## What they have that we don't, yet

- **Query is two streams.** SmartSoft's query pattern pairs a request with its answer by id. Ours pairs
  `request` / `response` ports by convention.
- **Identity is not refused at connect.** EtherCAT checks vendor, product and revision for each slot, and OPC UA has a
  standard nameplate. We merge what the device reports after the fact.

These two come from the vault research note *Robot Architecture vs Prior Art — M1 Connected* (2026-12-12), which
ranks them against milestone M1. A third gap from that note, configure separate from activate, has since closed:
like_keras A88 gave components the ROS 2 managed lifecycle.

## Sources

- C. Schlegel, *Composition, Separation of Roles and Model-Driven Approaches as Enabler of a Robotics Software
  Ecosystem*, RoboSoft, Royal Academy of Engineering, London, 13 Nov 2019:
  [talk](https://www.cs.york.ac.uk/robostar/robosoft/talks/christian-schlegel/),
  [slides](https://www.cs.york.ac.uk/robostar/robosoft/slides/Schlegel.pdf) (the component is slide 16).
- H. Bruyninckx, *The "5Cs"*, Eindhoven, 2 Oct 2013 (the QoS-aware composition pattern: functional computation,
  monitor, coordinator and configurator, composed into a component that is itself composable).
- [RobMoSys wiki](https://robmosys.eu/wiki/start): separation of levels and concerns, architectural patterns, digital
  data sheets. [SmartMDSD toolchain](https://github.com/Servicerobotics-Ulm/SmartMDSD-Toolchain).
- H. Bruyninckx et al., *The BRICS Component Model*, ACM SAC 2013.
- M. Radestock, S. Eisenbach, *Coordination in evolving systems*, 1996.
- S. Fleury, M. Herrb, R. Chatila, *GenoM: a tool for the specification and the implementation of operating modules
  in a distributed robot architecture*, IROS 1997.
- C. Schlegel, R. Wörz, *The software framework SmartSoft for implementing sensorimotor systems*, IROS 1999.
- [OROCOS RTT](https://docs.orocos.org/), [ROS 2 managed nodes](https://design.ros2.org/articles/node_lifecycle.html),
  [ros2_control](https://control.ros.org/), [Drake systems](https://drake.mit.edu/), [dora-rs](https://dora-rs.ai/),
  [Copper](https://github.com/copper-project/copper-rs).
- H. Simon, *The Architecture of Complexity*, 1962. D. Parnas, *On the Criteria to Be Used in Decomposing Systems into
  Modules*, 1972. C. Hewitt et al., *A Universal Modular ACTOR Formalism*, 1973. H. Mills et al., Cleanroom box
  structures (IBM, 1980s). A. Kay, *The Early History of Smalltalk*, 1993. A. Cockburn, *Hexagonal Architecture*,
  2005. J. Palermo, *The Onion Architecture*, 2008. G. Bernhardt, *Boundaries*, 2012. R. C. Martin, *The Clean
  Architecture*, 2012. J. Ousterhout, *A Philosophy of Software Design*, 2018.
- IEC 61131-3 (1993), IEC 61499 (2005), [AUTOSAR](https://www.autosar.org/),
  [EtherCAT](https://www.ethercat.org/), [OPC UA](https://opcfoundation.org/about/opc-technologies/opc-ua/).
