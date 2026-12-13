"""
depthHold — dive, hold the depth for a fixed time (Pixhawk ALT_HOLD), surface.

[start delay, disarmed] -> ALT_HOLD -> arm -> go to target_depth (from above or
below) -> hold hold_sec (all sticks 1500: the Pixhawk holds the depth)
-> go up to surface_depth -> disarm.

Ends by itself, so it also works with ./bs detach (no Ctrl+C needed). Our own
depth PID (DepthControl) is in depthHoldTest, which runs until Ctrl+C.

Parameters (defaults):  ./bs mission depthHold --ros-args -p hold_sec:=60.0
    hold_sec         30.0   time holding the depth
    start_delay_sec  0.0    disarmed wait first (e.g. 120 with ./bs detach)
    target_depth     -0.3   depth, metres (negative = below the surface)
    surface_depth    -0.2   at the end go up to this depth, then disarm (floats up)
    depth_timeout_sec 60.0  not at the depth in time -> the mission fails
    dive_pwm, surface_pwm   1410, 1590: speed of going down / up
"""

from py_trees.composites import Sequence

from bluespark_autonomy.mission_runtime import run_mission
from bluespark_autonomy.missions.common import (
    START_DEFAULTS, params, pause, start, surface_and_finish)

DEFAULTS = {**START_DEFAULTS, "hold_sec": 30.0}


def create_tree(node):
    p = params(node, DEFAULTS)
    mission = Sequence(name="Depth Hold", memory=True)
    start(mission, p)
    mission.add_child(pause("Hold depth", p["hold_sec"]))
    surface_and_finish(mission, p)
    return mission


def main(args=None):
    run_mission("depth_hold", create_tree, args=args)


if __name__ == "__main__":
    main()
