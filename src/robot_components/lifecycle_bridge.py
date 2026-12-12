"""`LifecycleBridge`: lifecycle as ports. A behaviour tree, or any upstream component, asks for a lifecycle transition
by sending a robot_msgs `std/LifecycleRequest`; the bridge applies it through like_keras A88's own verbs and answers
on the request stream's `interaction/UserResponse`, matched by `request_id` (docs/peps/0010).

    from robot_components import LifecycleBridge

    with lk.System("cell") as cell:
        ...
        bridge = cell.add(LifecycleBridge(), "lifecycle", lifecycle_request=pick_tree.o.lifecycle_request)
    # a request {kind: "component", target: "cell.arm.j2", verb: "deactivate", request_id: "t-7", ...}
    # -> UserResponse(request_id="t-7", status="done", header.meta={"state": "inactive", ...})

Zach, 2026-12-12 (like_keras reports/component-lifecycle-proposals-2026-12-12.html): proposal 4 "as an adapter over
A88's verbs, never a second lifecycle". So this module keeps no lifecycle state, no transition table and calls no
hook: a component request is `deployment.lifecycle.set(target, verb)`, a manager request is that deployment's own
manager's verb (`deployment.lifecycle.managers()[target].<verb>()`), and every refusal is A88's own text.

How each kind is applied, and WHY:

- **component** (configure / activate / deactivate / cleanup / shutdown): `set` is called inside this step. A88 lands a
  transition asked from inside a step at that step's boundary (under lockstep too, so a sim run stays
  deterministic); an illegal edge or an unknown path is refused at once. The answer goes out at the bridge's NEXT
  step, after reading the state the target actually reached: ``done`` if it got there, ``refused`` if it did not (a
  hook that raised at the boundary; A88 logs its reason on the deployment's log).
- **manager** (startup / pause / resume / reset / shutdown): run off the step, on one worker thread, and answered at
  the first step after it returns. WHY not inside the step: an A88 manager verb is a sequence of `set` calls that
  reads each member's state between them (startup = configure all, then activate all); inside a step every `set` is
  deferred to the boundary, so the sequence would read states that have not changed yet (startup refuses, reset
  only pauses). From another thread each `set` waits for its member's group between two steps, which is A88's
  intended use, and the manager's own roll-back holds. The price: under lockstep the step a manager verb lands at
  depends on thread timing. A step-safe manager verb is a like_keras gap (PEP 0010, "What like_keras is missing").

One answer per request: a request is its `request_id`, so a sender that repeats the same request (a tree leaf ticking
while it waits) is answered once. The answer is the final word only, ``done`` or ``refused`` (ROS ChangeState's one
response, A74's `lk call` waits for exactly these); one answer per step goes out, oldest first.

WHY a plain like_keras Component, not a RobotComponent (as ReadySignal): it has no driver, no status machine and no
part type; it is wiring infrastructure. WHY the ports are `lifecycle_request` / `lifecycle_response`: like_keras A74's
`lk call` pairs `X_request` with `X_response` and matches by `request_id`, so a shell can drive it unchanged.
"""

from __future__ import annotations

import collections
import concurrent.futures
from typing import Any

from like_keras.component import Component, In, Out
from robot_msgs.interaction import DONE, REFUSED, UserResponse
from robot_msgs.std import Header

# WHY a bound on the ids remembered: a request is answered once per id, and a long run must not grow without end. A
# sender that repeats an id after this many newer ones is answered again, which is harmless (A88 refuses the repeat
# as an illegal edge, or it is a no-op verb of a manager).
REMEMBERED_IDS = 256


def lifecycle_of(component: Component) -> Any:
    """The running deployment's `deployment.lifecycle` (like_keras.managed.Lifecycle) for `component`, else None.

    WHY through `_lk.live._deployment` (PEP 0010, "What like_keras is missing"): like_keras gives a running component
    its Deployment's `live` (A56, `ComponentState.live`) but no public way to its `lifecycle` (A88). This is the
    narrowest existing seam; it moves to a public one (`Live.lifecycle` or `ComponentState.lifecycle_api`) when
    like_keras adds it, and only this function changes."""
    live = getattr(component._lk, "live", None)
    deployment = getattr(live, "_deployment", None)
    return getattr(deployment, "lifecycle", None)


class LifecycleBridge(Component):
    """Applies each `std/LifecycleRequest` through like_keras A88's verbs and answers with a `UserResponse`."""

    lifecycle_request = In("std/LifecycleRequest", fresh=True, optional=True)  # one request; a repeat id is ignored
    lifecycle_response = Out("interaction/UserResponse")  # done | refused, request_id echoed, the state in header.meta

    def _reset(self) -> None:
        self._seen: collections.OrderedDict[str, None] = collections.OrderedDict()
        self._landing: list[tuple[Any, str]] = []  # (component request, the state it should reach), asked last step
        self._running: list[tuple[Any, concurrent.futures.Future]] = []  # manager requests on the worker
        self._answers: collections.deque[UserResponse] = collections.deque()
        self._worker: concurrent.futures.ThreadPoolExecutor | None = None

    def activate(self) -> None:
        self._reset()

    def deactivate(self) -> None:
        # WHY wait=False: a manager verb may be deactivating this very bridge; waiting for it here would deadlock
        if self._worker is not None:
            self._worker.shutdown(wait=False, cancel_futures=True)
        self._worker = None

    def forward(self, lifecycle_request=None):
        lifecycle = lifecycle_of(self)
        self._settle(lifecycle)
        if lifecycle_request is not None and self._new(lifecycle_request.request_id):
            self._apply(lifecycle, lifecycle_request)
        return self._answers.popleft() if self._answers else None

    # ------------------------------------------------------------ helpers

    def _new(self, request_id: str) -> bool:
        if request_id in self._seen:
            return False
        self._seen[request_id] = None
        while len(self._seen) > REMEMBERED_IDS:
            self._seen.popitem(last=False)
        return True

    def _apply(self, lifecycle: Any, request: Any) -> None:
        from like_keras.managed import LifecycleRefused

        if lifecycle is None:
            self._answer(request, REFUSED, f"{request.verb} {request.target} refused: this bridge is not running in a "
                         "like_keras deployment, so there is no lifecycle to drive (deployment.start() first)")
            return
        if request.kind == "manager":
            manager = lifecycle.managers().get(request.target)
            if manager is None:
                known = ", ".join(lifecycle.managers()) or "none"
                self._answer(request, REFUSED, f"no lifecycle manager {request.target!r}; this deployment's managers: "
                             f"{known}")
                return
            if self._worker is None:
                self._worker = concurrent.futures.ThreadPoolExecutor(1, thread_name_prefix="lifecycle_bridge")
            self._running.append((request, self._worker.submit(getattr(manager, request.verb))))
            return
        try:
            expected = lifecycle.set(request.target, request.verb)
        except (LifecycleRefused, TypeError) as refused:
            self._answer(request, REFUSED, str(refused), state=self._state(lifecycle, request.target))
            return
        self._landing.append((request, expected))

    def _settle(self, lifecycle: Any) -> None:
        """Answer what finished since the last step: component transitions that landed at the boundary, manager verbs
        the worker returned from."""
        landing, self._landing = self._landing, []
        for request, expected in landing:
            state = self._state(lifecycle, request.target)
            if state == expected:
                self._answer(request, DONE, f"{request.target} is {state}", state=state)
            else:
                self._answer(request, REFUSED, f"{request.verb} {request.target} refused at the step boundary: it is "
                             f"{state}, not {expected} (the reason is on the deployment's log)", state=state)
        running = []
        for request, future in self._running:
            if not future.done():
                running.append((request, future))
                continue
            manager = lifecycle.managers().get(request.target) if lifecycle is not None else None
            states = manager.states() if manager is not None else {}
            error = None if future.cancelled() else future.exception()
            if future.cancelled() or error is not None:
                why = "cancelled: the bridge was deactivated" if error is None else str(error)
                self._answer(request, REFUSED, why, states=states)
            else:
                self._answer(request, DONE, f"lifecycle manager {request.target}: {request.verb} done", states=states)
        self._running = running

    @staticmethod
    def _state(lifecycle: Any, target: str) -> str | None:
        try:
            return lifecycle.state(target)
        except Exception:  # an unknown path: there is no state to report
            return None

    def _answer(self, request: Any, status: str, text: str, state: str | None = None,
                states: dict[str, str] | None = None) -> None:
        # WHY the outcome in header.meta (the A59 utility_response convention): UserResponse stays the one answer type
        # of the request stream; `state` for a component, `state.<path>` per member for a manager
        meta = {"kind": request.kind, "target": request.target, "verb": request.verb}
        if state is not None:
            meta["state"] = state
        for where, value in (states or {}).items():
            meta[f"state.{where}"] = value
        self._answers.append(UserResponse(header=Header(stamp=self.now(), meta=meta), request_id=request.request_id,
                                          status=status, text=text))


__all__ = ["REMEMBERED_IDS", "LifecycleBridge", "lifecycle_of"]
