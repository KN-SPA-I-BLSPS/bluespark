'''
File: axis_controller.py

Purpose: Wrapper class for pid.py
'''
from bluespark_autonomy import instrumentation
from bluespark_autonomy.pid.pid import (
    make_depth_pid,
    make_heave_pid,
    make_pitch_pid,
    make_roll_pid,
    make_surge_pid,
    make_yaw_pid,
)



class AxisController:
    def __init__(self, control_hz=10.0, owner=""):
        # owner: name of the behaviour using this controller, added to traced PID steps
        self.owner = owner
        self.pids = {
            "yaw": make_yaw_pid(),
            "heave": make_heave_pid(),
            "surge": make_surge_pid(),
            "pitch": make_pitch_pid(),
            "roll": make_roll_pid(),
            "depth": make_depth_pid(),
        }
        self.dt = 1.0 / control_hz
        self.STOP_PWM = 1500

    def update(self, axis, error):
        pid = self.pids[axis]
        pwm = self._to_pwm(pid.update(error, self.dt))
        instrumentation.trace_pid(self.owner, axis, pid, pwm)
        return pwm

    def _to_pwm(self, bias):
        pwm = self.STOP_PWM + bias
        return int(max(1100, min(1900, pwm)))

    def reset(self, axis):
        self.pids[axis].reset()

    def reset_all(self):
        for pid in self.pids.values():
            pid.reset()
