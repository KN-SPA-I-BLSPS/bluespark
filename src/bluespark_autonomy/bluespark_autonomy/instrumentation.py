"""
File: instrumentation.py
Purpose: Autonomy trace points, logged to Zelos under the source "autonomy":

    pid/<axis>     each PID step: error, P, I, D, output, PWM, saturation
    rc_cmd/<axis>  each PWM command a behaviour sends; sent=False when the
                   control/set_<axis> service was not ready
    bt/tick        tick count, duration, root status, running behaviour
    bt/status      status of every behaviour
    blackboard     depth, heading, armed state and flight mode as read by the tree

Usage: call trace_mission(tree_manager, name) once after tree_manager.setup().
All calls are no-ops unless ZELOS_ENABLED=1.
"""

import time

import py_trees
from py_trees.common import Status

from bluespark_telemetry import tracing
from bluespark_telemetry.tracing import Field

SOURCE = "autonomy"

STATUS_CODES = {Status.INVALID: 0, Status.RUNNING: 1, Status.SUCCESS: 2, Status.FAILURE: 3}
STATUS_TABLE = {code: status.value for status, code in STATUS_CODES.items()}

# "blackboard" event field -> blackboard key written by BlackboardManager.
BLACKBOARD_KEYS = {
    "depth_m": "/depth/current_depth",
    "heading_deg": "/attitude/heading",
    "is_armed": "/state/is_armed",
    "flight_mode": "/state/flight_mode",
}

_PID_FIELDS = [
    Field("error", float),  # unit is set by the caller (e.g. deg, m)
    Field("p", float),
    Field("i", float),
    Field("d", float),
    Field("output", float),
    Field("pwm", int, "us"),
    Field("saturated", bool),
    Field("behaviour", str),
]
_RC_CMD_FIELDS = [
    Field("pwm", int, "us"),
    Field("sent", bool),
    Field("behaviour", str),
]


def trace_mission(tree_manager, name="autonomy"):
    """Enable tracing for this process and trace every tick of ``tree_manager``.

    Call once, after ``tree_manager.setup()``. ``name`` identifies the process
    and its recording; the recording is closed at exit.
    """
    tracing.setup_tracing(name)
    if not tracing.get().enabled:
        return
    tracer = _TreeTracer(tree_manager)
    tree_manager.add_pre_tick_handler(tracer.pre_tick)
    tree_manager.add_post_tick_handler(tracer.post_tick)


def trace_pid(owner, axis, pid, pwm):
    """Log the last step of ``pid`` (a pid.PID) and the PWM it was turned into."""
    terms = pid.last
    if terms is None:
        return
    tracing.get().event(SOURCE, f"pid/{axis}", _PID_FIELDS).log(
        error=terms.error,
        p=terms.p,
        i=terms.i,
        d=terms.d,
        output=terms.output,
        pwm=int(pwm),
        saturated=terms.saturated,
        behaviour=owner,
    )


def trace_rc_cmd(owner, axis, pwm, sent):
    """Log one PWM command for ``axis`` from behaviour ``owner``."""
    tracing.get().event(SOURCE, f"rc_cmd/{axis}", _RC_CMD_FIELDS).log(
        pwm=int(pwm), sent=bool(sent), behaviour=owner
    )


def _code(status):
    return STATUS_CODES.get(status, 0)


class _TreeTracer:
    def __init__(self, tree_manager):
        trace = tracing.get()
        self._failed = False
        self._tick_start_ns = None

        self._tick = trace.event(SOURCE, "bt/tick", [
            Field("count", int),
            Field("duration_ms", float, "ms"),
            Field("root", int, labels=STATUS_TABLE),
            Field("tip", str),
        ])

        # One field per behaviour; names are sanitized and de-duplicated.
        self._behaviours = []
        used = set()
        for behaviour in tree_manager.root.iterate():
            base = trace.sanitize(behaviour.name, kind="field")
            field, n = base, 2
            while field in used:
                field, n = f"{base} {n}", n + 1
            used.add(field)
            self._behaviours.append((field, behaviour))
        self._status = trace.event(SOURCE, "bt/status", [
            Field(field, int, labels=STATUS_TABLE) for field, _ in self._behaviours
        ])

        self._blackboard = trace.event(SOURCE, "blackboard", [
            Field("depth_m", float, "m"),
            Field("heading_deg", float, "deg"),
            Field("is_armed", bool),
            Field("flight_mode", str),
        ])

    def pre_tick(self, tree):
        self._tick_start_ns = time.perf_counter_ns()

    def post_tick(self, tree):
        # Never raise into the tick: stop tracing the tree on the first error.
        if self._failed:
            return
        try:
            self._log(tree)
        except Exception as exc:
            self._failed = True
            print(f"[zelos] behaviour tree tracing stopped: {exc!r}", flush=True)

    def _log(self, tree):
        duration_ms = 0.0
        if self._tick_start_ns is not None:
            duration_ms = (time.perf_counter_ns() - self._tick_start_ns) / 1e6
        tip = tree.root.tip()
        self._tick.log(
            count=tree.count,
            duration_ms=duration_ms,
            root=_code(tree.root.status),
            tip=tip.name if tip is not None else "",
        )
        self._status.log(**{field: _code(b.status) for field, b in self._behaviours})

        # Read the storage directly, so no blackboard keys need registering.
        storage = py_trees.blackboard.Blackboard.storage
        snapshot = {
            field: storage[key] for field, key in BLACKBOARD_KEYS.items() if key in storage
        }
        if "depth_m" in snapshot:
            snapshot["depth_m"] = float(snapshot["depth_m"])
        self._blackboard.log(**snapshot)
