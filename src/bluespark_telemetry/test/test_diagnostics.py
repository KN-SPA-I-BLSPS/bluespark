import os
import subprocess
import sys
from types import SimpleNamespace as Obj

import pytest

from bluespark_telemetry import tracing
from bluespark_telemetry.diagnostics import HOST_FIELDS, Host, Streams


def test_host(tmp_path):
    host = Host(tmp_path, tmp_path)
    assert host.sample()["undervoltage"] == -1
    for name, value in {
        "proc/stat": "cpu 10 0 0 10 0 0 0 0",
        "proc/uptime": "123.4 50",
        "proc/sys/kernel/random/boot_id": "boot-a",
        "proc/meminfo": "MemAvailable:  2048 kB",
        "sys/class/thermal/thermal_zone0/temp": "52300",
        "sys/class/hwmon/hwmon2/name": "rpi_volt",
        "sys/class/hwmon/hwmon2/in0_lcrit_alarm": "1",
    }.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(value)
    first = host.sample()
    assert first["boot_id"] == "boot-a" and first["uptime"] == 123.4
    assert first["available_ram"] == 2 and first["temperature"] == 52.3
    assert first["cpu"] == -1 and first["undervoltage"] == 1
    (tmp_path / "proc/stat").write_text("cpu 15 0 0 25 0 0 0 0")
    assert host.sample()["cpu"] == 25.0


def esc(sec):
    return Obj(header=Obj(stamp=Obj(sec=sec, nanosec=0)), rpm=123,
               current=1.5, voltage=12.0, count=7, temperature=32.0)


def test_age_per_motor(monkeypatch):
    streams = Streams(tracing.NullTracing(), ["state"], 8)
    now = 1.0
    monkeypatch.setattr("time.monotonic", lambda: now)
    assert streams.report()["state"] == -1
    streams.received("state")
    streams.motors("esc_status", Obj(esc_status=[esc(1), esc(0)]))
    now = 8.0
    streams.motors("esc_status", Obj(esc_status=[esc(1), esc(2)]))
    ages = streams.report()
    assert ages["state"] == ages["esc_status_1"] == 7
    assert ages["esc_status_2"] == 0
    assert ages["esc_status_3"] == ages["esc_telemetry_1"] == -1


def test_record_diagnostics(tmp_path):
    # The SDK keeps source schemas process-wide, even when a writer is closed.
    # Run the standalone recorder separately from the ROS bridge's vehicle source.
    pytest.importorskip("zelos_sdk")
    pytest.importorskip("pyarrow")
    subprocess.run([sys.executable, __file__, str(tmp_path)], check=True,
                   env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path),
                        "ZELOS_AGENT_URL": "grpc://127.0.0.1:9"})


def record_diagnostics(tmp_path):
    sdk = pytest.importorskip("zelos_sdk")
    pa = pytest.importorskip("pyarrow")
    trace = tracing.Tracing(sdk, "diagnostics")
    trace.start(str(tmp_path))
    try:
        streams = Streams(trace, ["state", "rc_out"], 8)
        trace.event("rpi", "health", HOST_FIELDS).log(**Host(tmp_path).sample())
        streams.motors("esc_telemetry", Obj(esc_telemetry=[esc(1), esc(0)]))
        streams.report()
    finally:
        trace.close()
    assert trace.sdk_errors == trace.dropped == 0
    with sdk.TraceReader(trace.trace_path) as reader:
        segments = [s.id for s in reader.list_data_segments()]
        span = reader.time_range()
        for field, expected in [("vehicle/esc_telemetry_1.rpm", 123),
                                ("vehicle/age.esc_telemetry_2", -1.0),
                                ("rpi/health.sequence", 1)]:
            data = reader.query(segments, ["*/" + field], span.start, span.end)
            table = pa.ipc.open_stream(data.to_arrow()).read_all()
            assert table.column(field).to_pylist() == [expected]


if __name__ == "__main__":
    record_diagnostics(sys.argv[1])
