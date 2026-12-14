"""Tests for zelos_bridge_node's TOPICS table with real ROS messages.

Skipped when rclpy or mavros_msgs is not available.
"""

import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from geometry_msgs.msg import Quaternion  # noqa: E402
from mavros_msgs.msg import OverrideRCIn, RCOut  # noqa: E402

from bluespark_telemetry import zelos_bridge_node as bridge  # noqa: E402
from bluespark_telemetry.tracing import Field  # noqa: E402



@pytest.mark.parametrize("topic, msg_type, event, fields", bridge.TOPICS)
def test_every_getter_reads_a_default_message(topic, msg_type, event, fields):
    msg = msg_type()
    names = set()
    for field, get in fields:
        assert isinstance(field, Field)
        assert field.name not in names, f"{event}: duplicate field {field.name}"
        names.add(field.name)
        value = get(msg)
        if value is not None:
            assert isinstance(value, field.type) or (
                field.type is float and isinstance(value, int)
            ), f"{event}.{field.name}: {type(value).__name__} is not {field.type.__name__}"


def test_rc_channels_are_named_axes_and_plain_ints():
    msg = OverrideRCIn()
    msg.channels = [1500, 1500, 1486, 1600, 1500, 1500] + [0] * 12
    getters = {f.name: get for f, get in _fields("rc_override")}
    assert getters["heave"](msg) == 1486 and type(getters["heave"](msg)) is int
    assert getters["yaw"](msg) == 1600


def test_short_rc_out_leaves_missing_channels_empty():
    msg = RCOut()
    msg.channels = [1100, 1200]
    values = [get(msg) for _f, get in _fields("rc_out")]
    assert values[:2] == [1100, 1200]
    assert values[2:] == [None] * (bridge.RC_OUT_CHANNELS - 2)


@pytest.mark.parametrize("rpy", [(10, -20, 135), (0, 0, -90), (-45, 30, 179)])
def test_euler_deg(rpy):
    roll, pitch, yaw = (math.radians(a) / 2 for a in rpy)
    q = Quaternion(
        w=math.cos(roll) * math.cos(pitch) * math.cos(yaw)
        + math.sin(roll) * math.sin(pitch) * math.sin(yaw),
        x=math.sin(roll) * math.cos(pitch) * math.cos(yaw)
        - math.cos(roll) * math.sin(pitch) * math.sin(yaw),
        y=math.cos(roll) * math.sin(pitch) * math.cos(yaw)
        + math.sin(roll) * math.cos(pitch) * math.sin(yaw),
        z=math.cos(roll) * math.cos(pitch) * math.sin(yaw)
        - math.sin(roll) * math.sin(pitch) * math.cos(yaw),
    )
    assert bridge.euler_deg(q) == pytest.approx(rpy)


def _fields(event):
    return next(fields for _t, _m, e, fields in bridge.TOPICS if e == event)


def test_bridge_heartbeat(tmp_path, monkeypatch):
    import json
    from mavros_msgs.msg import ESCTelemetry, ESCTelemetryItem

    pytest.importorskip("zelos_sdk")
    monkeypatch.setenv("ZELOS_ENABLED", "1")
    monkeypatch.setenv("ZELOS_AGENT_URL", "grpc://127.0.0.1:9")
    monkeypatch.setenv("ZELOS_TRACE_DIR", str(tmp_path))
    bridge.rclpy.init()
    trace = bridge.tracing.setup_tracing("test_bridge")
    node = None
    try:
        assert trace.enabled
        node = bridge.ZelosBridgeNode()
        item = ESCTelemetryItem(rpm=500)
        item.header.stamp.sec = 1
        node.streams.motors("esc_telemetry", ESCTelemetry(esc_telemetry=[item]))
        node._callback("rc_out", trace.event("vehicle", "rc_out", []),
                       _fields("rc_out"))(RCOut(channels=[1500, 1490]))
        node._tick()
        row = json.loads((tmp_path / "heartbeat.jsonl").read_text())
        assert row["pwm"] == [1500, 1490]
        assert "esc_telemetry_1" in row["age"]
        assert "esc_telemetry_2" not in row["age"]
    finally:
        if node is not None:
            node.destroy_node()
        bridge.tracing._reset_for_tests()
        bridge.rclpy.try_shutdown()
    assert trace.sdk_errors == 0
