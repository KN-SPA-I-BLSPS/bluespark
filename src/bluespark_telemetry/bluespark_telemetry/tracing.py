"""
Process-wide Zelos tracing (https://docs.zeloscloud.io/latest/).

The only module that imports ``zelos_sdk``. Guarantees for callers:

* ``Event.log()`` never blocks: events go to a bounded queue drained by a worker
  thread, and are dropped and counted when the queue is full. (The SDK may block
  when a connected agent falls behind.)
* Nothing raises: setup problems disable tracing, SDK errors are counted.

Each process also logs ``<service>/health`` (queue depth, dropped events, SDK
errors) once per second.

Environment, read by ``setup_tracing``:

    ZELOS_ENABLED    "1" or "true" enables tracing; otherwise every call is a no-op.
    ZELOS_AGENT_URL  agent to stream to (default localhost:2300).
    ZELOS_TRACE_DIR  directory for .trz recordings; unset disables recording.

Usage:

    from bluespark_telemetry import tracing
    from bluespark_telemetry.tracing import Field

    tracing.setup_tracing("my_process")
    event = tracing.get().event("source", "name", [Field("depth", float, "m")])
    event.log(depth=1.5)
"""

import atexit
from datetime import datetime
import os
import queue
import sys
import threading
import time
from typing import NamedTuple, Optional

# Matches the values launch's IfCondition accepts for ZELOS_ENABLED.
_TRUE = ("1", "true")

QUEUE_SIZE = 10000
HEALTH_PERIOD_S = 1.0
_CLOSE_TIMEOUT_S = 3.0
_MAX_REPORTED_ERRORS = 5


class Field(NamedTuple):
    """One field of an event.

    type:   float, int, bool or str
    unit:   e.g. "m", "deg", "us"
    labels: names for integer values, e.g. {0: "IDLE", 1: "RUNNING"}
    """

    name: str
    type: type
    unit: Optional[str] = None
    labels: Optional[dict] = None


# Python type -> zelos_sdk.DataType member.
_DATA_TYPES = {float: "Float64", int: "Int64", bool: "Boolean", str: "String"}

_HEALTH_FIELDS = [
    Field("queue_depth", int),
    Field("dropped", int),
    Field("sdk_errors", int),
]


def _default_log(message):
    print(f"[zelos] {message}", file=sys.stderr, flush=True)


class _NullEvent:
    __slots__ = ()

    def log(self, **values):
        pass


_NULL_EVENT = _NullEvent()


class NullTracing:
    """No-op tracing, used while tracing is disabled."""

    enabled = False
    trace_path = None
    dropped = 0
    sdk_errors = 0

    def event(self, source, name, fields):
        return _NULL_EVENT

    def sanitize(self, name, kind="field"):
        return name

    def close(self):
        pass


class Event:
    """Handle to one registered event. ``log()`` is non-blocking."""

    __slots__ = ("_tracing", "_handle")

    def __init__(self, tracing, handle):
        self._tracing = tracing
        self._handle = handle

    def log(self, **values):
        self._tracing._enqueue(self._handle, time.time_ns(), values)


class Tracing:
    """Active tracing: a worker thread forwards queued events to the SDK."""

    enabled = True

    def __init__(self, sdk, service, log=_default_log, queue_size=QUEUE_SIZE):
        self._sdk = sdk
        self._service = service
        self._log = log
        self._queue = queue.Queue(maxsize=queue_size)
        self._lock = threading.Lock()
        self._sources = {}
        self._events = {}
        self._writer = None
        self._health = None
        self._stop = threading.Event()
        self._closed = False
        self._worker = threading.Thread(
            target=self._run, name=f"zelos-{service}", daemon=True
        )
        self.trace_path = None
        self.dropped = 0
        self.sdk_errors = 0

    # --- setup -------------------------------------------------------------

    def start(self, trace_dir):
        """Open the recording (if trace_dir), connect to the agent, start the worker."""
        targets = []
        # Open the recording before any event is registered, so it holds every schema.
        if trace_dir:
            os.makedirs(trace_dir, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            path = os.path.join(trace_dir, f"{stamp}-{self._service}.trz")
            self._writer = self._sdk.TraceWriter(path)
            self._writer.open()
            self.trace_path = path
            targets.append(f"recording to {path}")
        # Non-blocking: the client connects and reconnects in the background.
        self._sdk.init(name=self._service)
        targets.append(f"streaming to {self._sdk.agent_url()}")
        health = self.event(self._service, "health", _HEALTH_FIELDS)
        self._health = health._handle if isinstance(health, Event) else None
        self._worker.start()
        self._log(f"Zelos tracing on for '{self._service}': {', '.join(targets)}")

    # --- registration (caller thread, once per event) ----------------------

    def event(self, source, name, fields):
        """Return the event ``source/name``, registering it on first use.

        ``fields`` is a list of ``Field`` with valid names (see ``sanitize()``).
        Later calls return the same handle and ignore ``fields``.
        """
        key = (source, name)
        event = self._events.get(key)
        if event is not None:
            return event
        with self._lock:
            event = self._events.get(key)
            if event is None:
                event = self._register(source, name, fields)
                self._events[key] = event
        return event

    def _register(self, source, name, fields):
        # Caller holds self._lock.
        try:
            src = self._sources.get(source)
            if src is None:
                src = self._sdk.TraceSource(self._sdk.sanitize_name(source, kind="source"))
                self._sources[source] = src
            event_name = self._sdk.sanitize_name(name, kind="event")
            handle = src.add_event(event_name, [self._metadata(f) for f in fields])
            for f in fields:
                if f.labels:
                    src.add_value_table(
                        event_name, f.name, {int(k): str(v) for k, v in f.labels.items()}
                    )
            return Event(self, handle)
        except Exception as exc:
            self._sdk_error(exc, f"registering {source}/{name}")
            return _NULL_EVENT

    def _metadata(self, field):
        data_type = getattr(self._sdk.DataType, _DATA_TYPES[field.type])
        if field.unit:
            return self._sdk.TraceEventFieldMetadata(field.name, data_type, field.unit)
        return self._sdk.TraceEventFieldMetadata(field.name, data_type)

    def sanitize(self, name, kind="field"):
        """Return ``name`` made valid as a Zelos name."""
        try:
            return self._sdk.sanitize_name(name, kind=kind)
        except Exception:
            return "unnamed"

    # --- logging -----------------------------------------------------------

    def _enqueue(self, handle, time_ns, values):
        if self._closed:
            return
        try:
            self._queue.put_nowait((handle, time_ns, values))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        next_health = time.monotonic() + HEALTH_PERIOD_S
        while not (self._stop.is_set() and self._queue.empty()):
            try:
                handle, time_ns, values = self._queue.get(timeout=0.2)
            except queue.Empty:
                pass
            else:
                try:
                    handle.log_at(time_ns, **values)
                except Exception as exc:
                    self._sdk_error(exc, "logging")
            now = time.monotonic()
            if now >= next_health:
                next_health = now + HEALTH_PERIOD_S
                self._log_health()

    def _log_health(self):
        if self._health is None:
            return
        try:
            self._health.log_at(
                time.time_ns(),
                queue_depth=self._queue.qsize(),
                dropped=self.dropped,
                sdk_errors=self.sdk_errors,
            )
        except Exception as exc:
            self._sdk_error(exc, "health")

    def _sdk_error(self, exc, what):
        self.sdk_errors += 1
        if self.sdk_errors <= _MAX_REPORTED_ERRORS:
            more = " (further errors are only counted)" if (
                self.sdk_errors == _MAX_REPORTED_ERRORS
            ) else ""
            self._log(f"Zelos error while {what}: {exc!r}{more}")

    # --- shutdown ----------------------------------------------------------

    def close(self):
        """Drain the queue, flush and close the recording. Idempotent."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._stop.set()
        if self._worker.is_alive():
            self._worker.join(timeout=_CLOSE_TIMEOUT_S)
        self._log_health()
        for src in self._sources.values():
            try:
                src.flush()
            except Exception as exc:
                self._sdk_error(exc, "flushing")
        if self._writer is not None:
            try:
                self._writer.close()
            except Exception as exc:
                self._sdk_error(exc, "closing the recording")
        summary = f"dropped {self.dropped} events, {self.sdk_errors} SDK errors"
        if self.trace_path:
            summary += f", recording: {self.trace_path}"
        self._log(f"Zelos tracing closed for '{self._service}': {summary}")


_current = NullTracing()


def get():
    """Return this process's tracing (``NullTracing`` until set up)."""
    return _current


def setup_tracing(service, log=None):
    """Set up tracing for this process from the environment.

    ``service`` names the process, its health event and its recording. Later
    calls return the first setup. Never raises: on failure it logs the reason
    and returns the no-op tracing.
    """
    global _current
    log = log or _default_log
    if _current.enabled:
        return _current
    if os.environ.get("ZELOS_ENABLED", "").strip().lower() not in _TRUE:
        log("Zelos tracing is off (set ZELOS_ENABLED=1 to turn it on)")
        return _current
    try:
        import zelos_sdk
    except ImportError as exc:
        log(f"Zelos tracing is off: zelos_sdk is not installed ({exc})")
        return _current
    tracing = Tracing(zelos_sdk, service, log=log)
    try:
        tracing.start(trace_dir=os.environ.get("ZELOS_TRACE_DIR", "").strip())
    except Exception as exc:
        log(f"Zelos tracing is off: setup failed: {exc!r}")
        if tracing._writer is not None:  # failed after the recording was opened
            try:
                tracing._writer.close()
            except Exception:
                pass
        return _current
    _current = tracing
    atexit.register(tracing.close)
    return tracing


def _reset_for_tests():
    global _current
    _current.close()
    _current = NullTracing()
