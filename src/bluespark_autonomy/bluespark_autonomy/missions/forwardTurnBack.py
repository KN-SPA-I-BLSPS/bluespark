# =============================================================================
# FIXME: NOT VERIFIED YET. This mission has not been checked or tested on the
# real vehicle (only on the bench / in the simulation). It may not work as
# described below: directions (which side of 1500 moves which way), durations
# and the ALT_HOLD start all still need testing at the pool.
# It is kept mainly as the EXAMPLE of how a mission plugs into ./bs
# (run_mission + missions/common.py + an entry in setup.py, see docs/bs.md).
# =============================================================================
"""
forwardTurnBack — swim forward, turn 180°, swim back.

[start delay, disarmed] -> ALT_HOLD (Pixhawk) -> arm -> go to target_depth (from
above or below) -> surge forward_sec
-> stop -> yaw turn_sec (~180°) -> stop -> surge forward_sec (back) -> stop
-> go up to surface_depth -> disarm.

Parameters (defaults):  ./bs mission forwardTurnBack --ros-args -p turn_sec:=3.5
    surge_pwm    1600   forward speed
    forward_sec  1.5    time forward (each way, short on purpose)
    yaw_pwm      1600   turning speed
    turn_sec     4.8    time turning: tune until it is 180° (4.0 s gave ~150°)
    pause_sec    2.0    stop between the moves
    target_depth -0.3   depth to swim at, metres (negative = below the surface)
    start_delay_sec, surface_depth, depth_timeout_sec, dive_pwm, surface_pwm:
    as in forward.py / missions/common.py
"""

from py_trees.composites import Sequence

from bluespark_autonomy.behaviours.hardcoded_actions import MoveRC
from bluespark_autonomy.mission_runtime import run_mission
from bluespark_autonomy.missions.common import (
    START_DEFAULTS, params, pause, start, surface_and_finish)

DEFAULTS = {
    **START_DEFAULTS,
    "surge_pwm": 1600,
    "forward_sec": 1.5,
    "yaw_pwm": 1600,
    "turn_sec": 4.8,
    "pause_sec": 2.0,
}


def create_tree(node):
    p = params(node, DEFAULTS)
    mission = Sequence(name="Forward, Turn 180, Back", memory=True)
    start(mission, p)
    mission.add_child(MoveRC("Swim Forward", duration_sec=p["forward_sec"], surge=p["surge_pwm"]))
    mission.add_child(pause("Stop 1", p["pause_sec"]))
    mission.add_child(MoveRC("Turn 180", duration_sec=p["turn_sec"], yaw=p["yaw_pwm"]))
    mission.add_child(pause("Stop 2", p["pause_sec"]))
    mission.add_child(MoveRC("Swim Back", duration_sec=p["forward_sec"], surge=p["surge_pwm"]))
    mission.add_child(pause("Stop 3", p["pause_sec"]))
    surface_and_finish(mission, p)
    return mission


def main(args=None):
    run_mission("forward_turn_back", create_tree, args=args)


if __name__ == "__main__":
    main()
