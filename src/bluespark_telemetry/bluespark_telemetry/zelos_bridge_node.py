"""
zelos_bridge_node: logs the ROS 2 topics in TOPICS to Zelos under the source "vehicle".

Started by governer.launch.py when ZELOS_ENABLED=1; configured through the
environment read by bluespark_telemetry.tracing.

Only raw values and presentation conversions (quaternion -> roll/pitch/yaw) are
computed here. Values the robot estimates, such as depth, are traced where the
robot computes them, so the trace shows the value the robot used.

Subscriptions use best-effort QoS, which matches reliable and best-effort
publishers. Timestamps are the receive time.
"""

from functools import partial
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ESCInfo, ESCStatus, ESCTelemetry, OverrideRCIn, RCOut, State, VfrHud
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, FluidPressure, Imu

from bluespark_telemetry import tracing
from bluespark_telemetry.tracing import Field
from bluespark_telemetry.diagnostics import Host, HOST_FIELDS, Streams

SOURCE = "vehicle"

# RC channel order used by rc_override_node.
RC_AXES = ("pitch", "roll", "heave", "yaw", "surge", "sway")
RC_OUT_CHANNELS = 8

# MAVLink MAV_STATE, for vehicle/state.system_status.
MAV_STATE = {
    0: "UNINIT",
    1: "BOOT",
    2: "CALIBRATING",
    3: "STANDBY",
    4: "ACTIVE",
    5: "CRITICAL",
    6: "EMERGENCY",
    7: "POWEROFF",
    8: "FLIGHT_TERMINATION",
}

def euler_deg(q):
    """Roll, pitch, yaw in degrees from a geometry_msgs Quaternion (ZYX order)."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _channel(i):
    """Getter for channel ``i`` as int, or None when the array is shorter.

    Fixed-size arrays arrive as numpy arrays, hence int().
    """
    return lambda m: int(m.channels[i]) if i < len(m.channels) else None


# (topic, message type, event name, [(Field, getter), ...])
TOPICS = [
    ("/mavros/state", State, "state", [
        (Field("connected", bool), lambda m: m.connected),
        (Field("armed", bool), lambda m: m.armed),
        (Field("guided", bool), lambda m: m.guided),
        (Field("manual_input", bool), lambda m: m.manual_input),
        (Field("mode", str), lambda m: m.mode),
        (Field("system_status", int, labels=MAV_STATE), lambda m: m.system_status),
    ]),
    ("/mavros/imu/data", Imu, "imu", [
        (Field("roll", float, "deg"), lambda m: euler_deg(m.orientation)[0]),
        (Field("pitch", float, "deg"), lambda m: euler_deg(m.orientation)[1]),
        (Field("yaw", float, "deg"), lambda m: euler_deg(m.orientation)[2]),
        (Field("gyro_x", float, "rad/s"), lambda m: m.angular_velocity.x),
        (Field("gyro_y", float, "rad/s"), lambda m: m.angular_velocity.y),
        (Field("gyro_z", float, "rad/s"), lambda m: m.angular_velocity.z),
        (Field("accel_x", float, "m/s^2"), lambda m: m.linear_acceleration.x),
        (Field("accel_y", float, "m/s^2"), lambda m: m.linear_acceleration.y),
        (Field("accel_z", float, "m/s^2"), lambda m: m.linear_acceleration.z),
    ]),
    ("/mavros/imu/static_pressure", FluidPressure, "pressure", [
        (Field("pressure", float, "Pa"), lambda m: m.fluid_pressure),
    ]),
    ("/mavros/local_position/pose", PoseStamped, "pose", [
        (Field("x", float, "m"), lambda m: m.pose.position.x),
        (Field("y", float, "m"), lambda m: m.pose.position.y),
        (Field("z", float, "m"), lambda m: m.pose.position.z),
    ]),
    ("/mavros/battery", BatteryState, "battery", [
        (Field("voltage", float, "V"), lambda m: m.voltage),
        (Field("current", float, "A"), lambda m: m.current),
        (Field("percentage", float), lambda m: m.percentage),
    ]),
    ("/mavros/vfr_hud", VfrHud, "vfr_hud", [
        (Field("heading", float, "deg"), lambda m: float(m.heading)),
        (Field("altitude", float, "m"), lambda m: m.altitude),
        (Field("climb", float, "m/s"), lambda m: m.climb),
        (Field("throttle", float), lambda m: m.throttle),
    ]),
    ("/mavros/rc/override", OverrideRCIn, "rc_override", [
        (Field(axis, int, "us"), _channel(i)) for i, axis in enumerate(RC_AXES)
    ]),
    ("/mavros/rc/out", RCOut, "rc_out", [
        (Field(f"ch{i + 1}", int, "us"), _channel(i)) for i in range(RC_OUT_CHANNELS)
    ]),
]


class ZelosBridgeNode(Node):
    """Logs every message on TOPICS as one Zelos event."""

    def __init__(self):
        super().__init__("zelos_bridge_node")
        trace = tracing.get()
        self._subs = []
        if not trace.enabled:
            self.get_logger().warning("Zelos tracing is off; the bridge logs nothing")
            return
        self.streams = Streams(trace, [row[2] for row in TOPICS], RC_OUT_CHANNELS)
        self.directory = Path(trace.trace_path).parent if trace.trace_path else None
        self.host = Host(self.directory or "/")
        self.heartbeat = trace.event("rpi", "health", HOST_FIELDS)
        self.latest = {}
        for topic, msg_type, group in [
            ("/mavros/esc_telemetry/telemetry", ESCTelemetry, "esc_telemetry"),
            ("/mavros/esc_status/status", ESCStatus, "esc_status"),
            ("/mavros/esc_status/info", ESCInfo, "esc_info"),
        ]:
            self._subs.append(self.create_subscription(
                msg_type, topic, partial(self.streams.motors, group), qos_profile_sensor_data
            ))
        for topic, msg_type, event_name, fields in TOPICS:
            event = trace.event(SOURCE, event_name, [field for field, _ in fields])
            self._subs.append(
                self.create_subscription(
                    msg_type, topic, self._callback(event_name, event, fields), qos_profile_sensor_data
                )
            )

        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"Bridging {len(self._subs)} topics to Zelos")

    def _tick(self):
        sample = self.host.sample()
        self.heartbeat.log(**sample)
        ages = self.streams.report()
        if self.directory is None:
            return
        # A small independent log survives a missing agent or an unfinished .trz.
        trace = tracing.get()
        record = dict(time=time.time(), **sample, **self.latest,
                      dropped=trace.dropped, sdk_errors=trace.sdk_errors,
                      age={k: round(v, 2) for k, v in ages.items() if v >= 0})
        path = self.directory / "heartbeat.jsonl"
        try:
            if path.exists() and path.stat().st_size >= 2 * 1024 * 1024:
                path.replace(path.with_suffix(".jsonl.1"))
            with path.open("a") as out:
                out.write(json.dumps(record) + "\n")
        except OSError as exc:
            self.get_logger().warning(f"Heartbeat: {exc}", throttle_duration_sec=30.0)

    def _callback(self, topic, event, fields):
        def callback(msg):
            try:
                values = {field.name: get(msg) for field, get in fields}
            except Exception as exc:
                self.get_logger().warning(
                    f"Cannot convert {topic}: {exc!r}", throttle_duration_sec=10.0
                )
                return
            self.streams.received(topic)
            if topic == "state":
                self.latest["connected"] = msg.connected
                self.latest["armed"] = msg.armed
            elif topic == "rc_out":
                self.latest["pwm"] = [int(v) for v in msg.channels[:RC_OUT_CHANNELS]]
            event.log(**{name: v for name, v in values.items() if v is not None})

        return callback


def main(args=None):
    rclpy.init(args=args)
    tracing.setup_tracing("zelos_bridge")
    node = ZelosBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        tracing.get().close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
