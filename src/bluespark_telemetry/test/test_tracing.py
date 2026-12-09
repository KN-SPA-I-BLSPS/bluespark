"""Tests for bluespark_telemetry.tracing.

The round-trip test needs zelos-sdk but no agent: it records a .trz and reads it back.
"""

import os
import threading
import time
import types

import pytest

from bluespark_telemetry import tracing
from bluespark_telemetry.tracing import Field


@pytest.fixture(autouse=True)
def clean_tracing(monkeypatch):
    for name in ("ZELOS_ENABLED", "ZELOS_TRACE_DIR", "ZELOS_AGENT_URL"):
        monkeypatch.delenv(name, raising=False)
    tracing._reset_for_tests()
    yield
    tracing._reset_for_tests()


def test_disabled_by_default_is_a_noop():
    messages = []
    trace = tracing.setup_tracing("test", log=messages.append)
    assert trace is tracing.get()
    assert not trace.enabled
    trace.event("src", "evt", [Field("x", float)]).log(x=1.0)  # must not raise
    trace.close()
    assert "off" in messages[0]


def test_unknown_flag_value_keeps_tracing_off(monkeypatch):
    monkeypatch.setenv("ZELOS_ENABLED", "maybe")
    assert not tracing.setup_tracing("test", log=lambda _m: None).enabled


class _BlockingHandle:
    """Event handle whose log_at blocks until released, like a stalled agent."""

    def __init__(self):
        self.release = threading.Event()
        self.logged = 0

    def log_at(self, time_ns, **values):
        self.release.wait(timeout=5.0)
        self.logged += 1


def _fake_sdk(handle):
    class _Source:
        def __init__(self, name):
            self.name = name

        def add_event(self, name, fields):
            return handle

        def add_value_table(self, event, field, mapping):
            pass

        def flush(self):
            pass

    return types.SimpleNamespace(
        TraceSource=_Source,
        TraceEventFieldMetadata=lambda *args: args,
        DataType=types.SimpleNamespace(
            Float64="Float64", Int64="Int64", Boolean="Boolean", String="String"
        ),
        sanitize_name=lambda name, kind="source": name,
        init=lambda name=None: None,
        agent_url=lambda: "http://fake:2300",
        TraceWriter=None,
    )


def test_log_never_blocks_and_counts_drops():
    handle = _BlockingHandle()
    trace = tracing.Tracing(_fake_sdk(handle), "test", log=lambda _m: None, queue_size=5)
    trace.start(trace_dir="")
    event = trace.event("src", "evt", [Field("x", float)])

    start = time.perf_counter()
    for i in range(100):
        event.log(x=float(i))
    elapsed = time.perf_counter() - start

    assert elapsed < 0.5, f"log() blocked for {elapsed:.3f}s"
    assert trace.dropped >= 90  # queue holds 5, the worker holds at most 1
    handle.release.set()
    trace.close()
    assert handle.logged >= 1


def test_sdk_errors_are_counted_not_raised():
    class _BadHandle:
        def log_at(self, time_ns, **values):
            raise ValueError("bad field")

    messages = []
    trace = tracing.Tracing(_fake_sdk(_BadHandle()), "test", log=messages.append)
    trace.start(trace_dir="")
    trace.event("src", "evt", [Field("x", float)]).log(x=1.0)
    trace.close()
    assert trace.sdk_errors >= 1
    assert any("bad field" in m for m in messages)


def test_round_trip_to_trz_without_agent(monkeypatch, tmp_path):
    zelos_sdk = pytest.importorskip("zelos_sdk")
    pa = pytest.importorskip("pyarrow")
    monkeypatch.setenv("ZELOS_ENABLED", "1")
    monkeypatch.setenv("ZELOS_TRACE_DIR", str(tmp_path))
    # Unused port: keeps test events out of any running agent.
    monkeypatch.setenv("ZELOS_AGENT_URL", "http://127.0.0.1:9")

    trace = tracing.setup_tracing("test", log=lambda _m: None)
    assert trace.enabled
    pid = trace.event("autonomy", "pid/yaw", [
        Field("error", float),
        Field("pwm", int, "us"),
        Field("saturated", bool),
        Field("behaviour", str),
    ])
    behaviour = trace.sanitize("Hold -1.0 m")
    status = trace.event("autonomy", "bt/status", [
        Field(behaviour, int, labels={0: "INVALID", 1: "RUNNING"}),
    ])
    # The same source and name return the first handle.
    assert trace.event("autonomy", "pid/yaw", []) is pid

    for i in range(50):
        pid.log(error=float(i), pwm=1500 + i, saturated=False, behaviour="Approach Gate")
        status.log(**{behaviour: i % 2})
    trace.close()
    assert trace.sdk_errors == 0

    path = trace.trace_path
    assert path and os.path.exists(path)
    with zelos_sdk.TraceReader(path) as reader:
        segments = [s.id for s in reader.list_data_segments()]
        fields = {
            f.path: f
            for src in reader.list_fields()
            for evt in src.events
            for f in evt.fields
        }
        assert fields["*/autonomy/pid/yaw.pwm"].unit == "us"
        assert "*/test/health.dropped" in fields
        assert fields[f"*/autonomy/bt/status.{behaviour}"].value_table == {
            0: "INVALID",
            1: "RUNNING",
        }
        span = reader.time_range()
        result = reader.query(segments, ["*/autonomy/pid/yaw.pwm"], span.start, span.end)
        table = pa.ipc.open_stream(result.to_arrow()).read_all()
        assert table.num_rows == 50
        assert table.column("autonomy/pid/yaw.pwm").to_pylist()[-1] == 1549
