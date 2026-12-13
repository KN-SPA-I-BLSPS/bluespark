"""
forward — swim straight ahead at a held depth.

[start delay, disarmed] -> ALT_HOLD -> arm -> go to target_depth (from above or
below) -> surge forward_sec -> stop -> go up to surface_depth -> disarm.

Parameters (defaults):  ./bs mission forward --ros-args -p forward_sec:=8.0
    surge_pwm        1600   forward speed (if it goes backwards: 1400)
    forward_sec      1.5    time forward (short on purpose)
    start_delay_sec  0.0    disarmed wait first (e.g. 120 with ./bs detach)
    target_depth     -0.3   depth, metres (negative = below the surface)
    surface_depth    -0.2   at the end go up to this depth, then disarm (floats up)
    depth_timeout_sec 60.0  not at the depth in time -> the mission fails
    dive_pwm, surface_pwm   1410, 1590: speed of going down / up
"""

from py_trees.composites import Sequence

from bluespark_autonomy.behaviours.hardcoded_actions import MoveRC
from bluespark_autonomy.mission_runtime import run_mission
from bluespark_autonomy.missions.common import (
    START_DEFAULTS, params, pause, start, surface_and_finish)

DEFAULTS = {**START_DEFAULTS, "surge_pwm": 1600, "forward_sec": 1.5}


def create_tree(node):
    p = params(node, DEFAULTS)
    mission = Sequence(name="Forward", memory=True)
    start(mission, p)
    mission.add_child(MoveRC("Swim Forward", duration_sec=p["forward_sec"], surge=p["surge_pwm"]))
    mission.add_child(pause("Stop", 2.0))
    surface_and_finish(mission, p)
    return mission


def main(args=None):
    run_mission("forward", create_tree, args=args)


if __name__ == "__main__":
    main()
