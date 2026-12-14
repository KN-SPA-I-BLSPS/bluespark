# bluespark_telemetry

[Raspberry Pi deployment and diagnostics (PL)](../../ZELOS.md)

Tracing to [Zelos](https://docs.zeloscloud.io/latest/): live streaming to a Zelos agent and
recording to `.trz` files.

- **`tracing.py`** is the process-wide facade and the only module that imports `zelos_sdk`.
  - `log()` never blocks. Events go to a bounded queue drained by a worker thread; when the
    queue is full, events are dropped and counted.
  - Nothing raises. Setup problems disable tracing, and SDK errors are counted.
- **`zelos_bridge_node`** logs ROS 2 topics under the source `vehicle`.

Autonomy trace points live in `bluespark_autonomy/instrumentation.py` (source `autonomy`).

## Configuration

| Variable | Meaning |
|---|---|
| `ZELOS_ENABLED` | `1` or `true` enables tracing. Otherwise every call is a no-op and the bridge is not launched. |
| `ZELOS_AGENT_URL` | The agent to stream to. Default: `localhost:2300`. |
| `ZELOS_TRACE_DIR` | Directory for recordings, one `<timestamp>-<name>.trz` file per process. Unset disables recording. |

Recording does not need an agent. Events logged while the agent is unreachable are only in
the recording.

## Usage

**Trace a mission.** Add one call after the tree is set up:

```python
from bluespark_autonomy.instrumentation import trace_mission

tree_manager.setup(node=node, timeout=15.0)
trace_mission(tree_manager, "my_mission")  # run_mission() already does this for every mission
```

This also enables PID and RC-command tracing in any behaviour of that process.

**Bridge a topic.** Add a row to `TOPICS` in `zelos_bridge_node.py`, with one `(Field, getter)`
pair per field:

```python
("/mavros/battery", BatteryState, "battery", [
    (Field("voltage", float, "V"), lambda m: m.voltage),
]),
```

**Trace other values** through the facade:

```python
from bluespark_telemetry import tracing
from bluespark_telemetry.tracing import Field

tracing.setup_tracing("my_process")
event = tracing.get().event("source", "name", [Field("state", int, labels={0: "IDLE"})])
event.log(state=0)
```

## Signals

**`vehicle`** (from `zelos_bridge_node`)

| Event | Topic | Fields |
|---|---|---|
| `state` | `/mavros/state` | connected, armed, guided, manual_input, mode, system_status |
| `imu` | `/mavros/imu/data` | roll, pitch, yaw (deg); gyro_x/y/z; accel_x/y/z |
| `pressure` | `/mavros/imu/static_pressure` | pressure (Pa) |
| `pose` | `/mavros/local_position/pose` | x, y, z |
| `battery` | `/mavros/battery` | voltage, current, percentage |
| `vfr_hud` | `/mavros/vfr_hud` | heading, altitude, climb, throttle |
| `rc_override` | `/mavros/rc/override` | pitch, roll, heave, yaw, surge, sway (µs) |
| `rc_out` | `/mavros/rc/out` | ch1–ch8 (µs) |

**`autonomy`** (from `instrumentation.py`)

| Event | Fields |
|---|---|
| `pid/<axis>` | error, p, i, d, output, pwm, saturated, behaviour |
| `rc_cmd/<axis>` | pwm, sent, behaviour |
| `bt/tick` | count, duration_ms, root, tip |
| `bt/status` | one status field per behaviour |
| `blackboard` | depth_m, is_armed, flight_mode |

**`<name>/health`**, from every process each second: queue_depth, dropped, sdk_errors.

## Derived values

Telemetry does not re-implement robot logic.

- The bridge logs raw values, plus conversions that only change how a value is presented,
  such as quaternion to roll/pitch/yaw.
- Estimates the robot acts on, such as depth, are traced where the robot computes them.

## Tests

```bash
colcon test --packages-select bluespark_telemetry && colcon test-result --verbose
```

The tests cover the facade (off switch, non-blocking `log()`, error handling, and a `.trz`
round trip without an agent) and every bridge getter on real ROS messages.
