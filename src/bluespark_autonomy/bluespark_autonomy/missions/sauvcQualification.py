from py_trees.composites import Sequence
from py_trees.timers import Timer

from bluespark_autonomy.behaviours.actions import TurnBy
from bluespark_autonomy.behaviours.hardcoded_actions import MoveRC
from bluespark_autonomy.mission_runtime import run_mission
from bluespark_autonomy.missions.common import finish, params, pause, start_in_althold

DEFAULTS = {
    "start_delay_sec": 0.0,
    "dive_pwm": 1400,
    "dive_sec": 3.0,
    "surge_pwm": 1700,
    "forward_sec": 10.0,
    "turn_deg": 180.0,
    "turn_clockwise": True,
    "turn_pwm_offset": 100,
    "pause_sec": 2.0,
    "surface_pwm": 1600,
    "surface_sec": 3.0,
}


def create_tree(node):
    p = params(node, DEFAULTS)
    mission = Sequence(name="SAUVC Qualification", memory=True)

    if p["start_delay_sec"] > 0:
        mission.add_child(
            Timer(
                name=f"Start delay {p['start_delay_sec']:g} s, DISARMED",
                duration=p["start_delay_sec"],
            )
        )
    start_in_althold(mission)  # ALT_HOLD, confirmed, arm

    mission.add_child(MoveRC("Dive", duration_sec=p["dive_sec"], heave=p["dive_pwm"]))
    mission.add_child(pause("Settle at depth", 3.0))
    mission.add_child(
        MoveRC("Swim forward", duration_sec=p["forward_sec"], surge=p["surge_pwm"])
    )
    mission.add_child(pause(name="Wait before turning", seconds=p["pause_sec"]))
    mission.add_child(
        TurnBy(
            name="Turn",
            angle_deg=p["turn_deg"],
            clockwise=p["turn_clockwise"],
            fast_pwm=p["turn_pwm_offset"],
        )
    )
    mission.add_child(pause("Wait before coming back", p["pause_sec"]))
    mission.add_child(
        MoveRC("Swim back", duration_sec=p["forward_sec"], surge=p["surge_pwm"])
    )
    mission.add_child(pause(name="Wait before surfacing", seconds=p["pause_sec"]))
    mission.add_child(
        MoveRC("Surface", duration_sec=p["surface_sec"], heave=p["surface_pwm"])
    )

    finish(mission)
    return mission


def main(args=None):
    run_mission("sauvc_qualification", create_tree, args=args)


if __name__ == "__main__":
    main()
