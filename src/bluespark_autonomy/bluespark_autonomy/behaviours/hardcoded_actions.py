"""
File: hardcoded_actions.py
Purpose: Simple behavior mostly for developmnet and testing whether.
"""

import py_trees
import time
from bluespark_autonomy.instrumentation import trace_rc_cmd
from bluespark_interfaces.srv import SetRCOverride

# ==============================================================================
# PHASE 1: PRE-FLIGHT SETUP & SYSTEM STATE MANAGEMENT
# ==============================================================================


class MoveRC(py_trees.behaviour.Behaviour):
    """
    Purpose:
        Executes an open-loop movement by sending PWM values (1100-1900) to the
        RCOverrideNode services. Maintains the command for a specified duration,
        then automatically stops the vehicle upon completion or preemption.

    Usage:
        Add to a Sequence node. 1500 means stop.
        Example:
            MoveRC("Move Forward", duration_sec=5.0, surge=1600)
    """

    def __init__(self, name, duration_sec, pitch=1500, roll=1500, heave=1500, yaw=1500, surge=1500, sway=1500):
        super().__init__(name)
        self.duration_sec = duration_sec

        # PWM values for 6 DOF
        self.cmd_values = {
            'pitch': pitch, 'roll': roll, 'heave': heave,
            'yaw': yaw, 'surge': surge, 'sway': sway
        }

        self.clients = {}
        self.start_time = None
        self.unavailable = []

    def setup(self, **kwargs):
        try:
            node = kwargs['node']
            # Create clients for all 6 degree-of-freedom services
            self.clients['pitch'] = node.create_client(SetRCOverride, 'control/set_pitch')
            self.clients['roll'] = node.create_client(SetRCOverride, 'control/set_roll')
            self.clients['heave'] = node.create_client(SetRCOverride, 'control/set_heave')
            self.clients['yaw'] = node.create_client(SetRCOverride, 'control/set_yaw')
            self.clients['surge'] = node.create_client(SetRCOverride, 'control/set_surge')
            self.clients['sway'] = node.create_client(SetRCOverride, 'control/set_sway')
        except KeyError:
            self.logger.error("ROS 2 node reference missing in setup()!")

    def _send_commands(self, values_dict):
        """Helper method to send asynchronous requests to all axes.
        Returns the axes whose service was unavailable (command NOT sent)."""
        unavailable = []
        for axis, pwm in values_dict.items():
            sent = self.clients[axis].service_is_ready()
            trace_rc_cmd(self.name, axis, pwm, sent)
            if sent:
                req = SetRCOverride.Request()
                req.pwm_value = pwm
                self.clients[axis].call_async(req)
            else:
                self.logger.warning(f"[{self.name}] Service for {axis} is unavailable!")
                unavailable.append(axis)
        return unavailable

    def initialise(self):
        self.logger.info(f"[{self.name}] Starting movement for {self.duration_sec}s")
        self.logger.debug(f"[{self.name}] Commands: {self.cmd_values}")

        # Send targeted movement commands and start the timer
        self.unavailable = self._send_commands(self.cmd_values)
        self.start_time = time.time()

    def update(self):
        # A command that could not be sent = the movement is not happening: fail.
        if self.unavailable:
            self.feedback_message = f"control service unavailable: {', '.join(self.unavailable)}"
            return py_trees.common.Status.FAILURE
        # Check if the requested time has elapsed
        if time.time() - self.start_time >= self.duration_sec:
            self.logger.info(f"[{self.name}] Movement completed.")
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        # SAFETY GUARANTEE: Always send 1500 (STOP) to all axes upon exiting the node.
        # This executes on SUCCESS, FAILURE, or if preempted by a higher-level timeout.
        self.logger.debug(f"[{self.name}] Terminating - Sending STOP (1500) to all thrusters.")
        stop_values = {axis: 1500 for axis in self.cmd_values.keys()}
        self._send_commands(stop_values)
