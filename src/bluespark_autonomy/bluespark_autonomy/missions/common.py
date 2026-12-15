"""
common.py — building blocks shared by the test missions.

Every test mission (start() ... surface_and_finish()):
  0. takes the depth at the surface as zero (ZeroDepth: ArduSub's depth is
     altitude above sea level, e.g. -2.53 m at the surface with an EKF origin
     set), so start the mission with the vehicle out of the water or floating,
     disarmed. Then optionally waits start_delay_sec DISARMED (./bs detach:
     unplug the laptop, put the vehicle in the water),
  1. sets the Pixhawk's own depth hold: mode ALT_HOLD, and CONFIRMS it
     (fails if the Pixhawk does not switch, e.g. no depth sensor),
  2. arms (ArmRobot fails if the Pixhawk refuses, e.g. a pre-arm check),
  3. goes to target_depth, from above or below (ReachDepth: depth from the
     Pixhawk, /mavros/vfr_hud); then the Pixhawk holds that depth,
  4. moves open-loop (fixed PWM for a fixed time, MoveRC),
  5. goes up to surface_depth (ReachDepth), stops, disarms: it floats up the rest.
In ALT_HOLD heave is a climb rate, not thrust, and a dead zone around 1500
(THR_DZ) means "hold": dive_pwm / surface_pwm must be outside it.
Any step that fails stops the mission there (exit code 3); ./bs mission then
disarms and sets all thrusters to 1500 anyway.

Movements are time-based: the durations / PWMs are ROS parameters, tune them
at the pool without changing code, e.g.
    ./bs mission forwardTurnBack --ros-args -p turn_sec:=3.5
Which way a PWM above 1500 turns / moves the vehicle is not confirmed yet:
if it goes the wrong way, use the other side of 1500 (e.g. 1400 instead of 1600).
"""

from py_trees.timers import Timer
from rcl_interfaces.msg import ParameterDescriptor

from bluespark_autonomy.behaviours.actions import ReachDepth, ZeroDepth
from bluespark_autonomy.behaviours.control import ArmRobot, SetFlightMode, WaitForMode
from bluespark_autonomy.behaviours.hardcoded_actions import MoveRC

# Parameters of start() / surface_and_finish(), shared by the test missions:
# DEFAULTS = {**START_DEFAULTS, ...the mission's own...}
START_DEFAULTS = {
    "start_delay_sec": 0.0,  # disarmed wait first (e.g. 120 with ./bs detach)
    "target_depth": -0.3,  # metres, negative = below the surface
    # At the end go up until at least this shallow, then disarm. Not 0: the
    # depth sensor stays below the waterline while the vehicle floats.
    "surface_depth": -0.2,
    "depth_timeout_sec": 60.0,  # each depth change; not there in time -> the mission fails
    "dive_pwm": 1410,  # speed of going down / up: just outside the dead zone
    "surface_pwm": 1590,
}


def params(node, defaults):
    """Declare the mission's parameters, log the values used, return them as a dict.

    Typing is loose on purpose: `-p turn_sec:=3` (an int) is fine for a float
    default and is converted to 3.0; a value that is not a number fails the
    mission with a clear message.
    """
    loose = ParameterDescriptor(dynamic_typing=True)
    values = {}
    for key, default in defaults.items():
        raw = node.declare_parameter(key, default, loose).value
        try:
            values[key] = type(default)(raw)
        except (TypeError, ValueError):
            raise ValueError(f"parameter {key}:={raw!r} must be a number like {default!r}")
    node.get_logger().info(
        "Parameters: " + ", ".join(f"{key}={value}" for key, value in values.items())
    )
    return values


def start_in_althold(mission):
    """ALT_HOLD (Pixhawk depth hold), confirmed, then arm."""
    mission.add_child(SetFlightMode(name="Set ALT_HOLD", mode="ALT_HOLD"))
    mission.add_child(WaitForMode(name="Confirm ALT_HOLD", mode="ALT_HOLD", timeout_sec=5.0))
    mission.add_child(ArmRobot(name="Arm", arm=True))


def start(mission, p):
    """Zero depth, start delay (disarmed), ALT_HOLD + arm, go to target_depth.

    p: params() of START_DEFAULTS.
    """
    for key in ("target_depth", "surface_depth"):
        if p[key] >= 0:
            raise ValueError(f"{key}:={p[key]} must be negative (below the surface)")
    if p["surface_depth"] <= p["target_depth"]:
        raise ValueError(f"surface_depth:={p['surface_depth']} must be shallower than "
                         f"target_depth:={p['target_depth']}")
    # Before the start delay: at that moment the vehicle is surely at the surface.
    mission.add_child(ZeroDepth(name="Zero depth"))
    if p["start_delay_sec"] > 0:
        mission.add_child(
            Timer(name=f"Start delay {p['start_delay_sec']:g} s, DISARMED",
                  duration=p["start_delay_sec"]))
    start_in_althold(mission)
    mission.add_child(_reach_depth(f"Reach {p['target_depth']:g} m", p, p["target_depth"]))
    mission.add_child(pause("Settle at depth", 3.0))


def surface_and_finish(mission, p):
    """Go up to surface_depth, stop, disarm; p: params() of START_DEFAULTS."""
    mission.add_child(_reach_depth("Surface", p, p["surface_depth"], rise_only=True))
    finish(mission)


def _reach_depth(name, p, depth, rise_only=False):
    return ReachDepth(
        name, target_depth=depth, dive_pwm=p["dive_pwm"], surface_pwm=p["surface_pwm"],
        timeout_sec=p["depth_timeout_sec"], rise_only=rise_only)


def pause(name, seconds):
    """All thrusters 1500 for a while (let the vehicle settle)."""
    return MoveRC(name, duration_sec=seconds)


def finish(mission, settle_sec=1.0):
    mission.add_child(pause("Stop", settle_sec))
    mission.add_child(ArmRobot(name="Disarm", arm=False))
    mission.add_child(SetFlightMode(name="Back to MANUAL", mode="MANUAL"))
