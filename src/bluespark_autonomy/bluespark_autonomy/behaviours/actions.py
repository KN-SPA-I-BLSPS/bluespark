"""
File actions.py
Purpose: Storing most commonly used behaviours responsible for movement
"""

import time
from math import hypot

import py_trees

from bluespark_autonomy.angles import wrap180
from bluespark_autonomy.instrumentation import trace_rc_cmd
from bluespark_autonomy.pid.axis_controller import AxisController
from bluespark_interfaces.srv import SetRCOverride

"""
Purpose: Base class for other more complicated actions, having
        functions that most of actions would implement otherwise.
"""


class BaseRCBehaviour(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, active_axes: list):
        super().__init__(name=name)
        self.active_axes = active_axes
        self.clients = {}
        self.axis_controller = AxisController(owner=name)

    def setup(self, **kwargs):
        try:
            node = kwargs["node"]
            for axis in self.active_axes:
                self.clients[axis] = node.create_client(
                    SetRCOverride, f"control/set_{axis}"
                )
        except KeyError:
            self.logger.error(f"[{self.name}] ROS 2 node reference missing in setup()!")

    def _send_single_pwm(self, axis, pwm_value):
        sent = axis in self.clients and self.clients[axis].service_is_ready()
        if sent:
            req = SetRCOverride.Request(pwm_value=int(pwm_value))
            self.clients[axis].call_async(req)
        trace_rc_cmd(self.name, axis, pwm_value, sent)

    def terminate(self, new_status):
        for axis in self.active_axes:
            self._send_single_pwm(axis, self.axis_controller.STOP_PWM)


"""
Behaviour that tries to go throuhg a get, using computer vision, it does it with 3 seperate parts:
    1. Searching - drone spins while it finds a gate
    2. Approaching - drone approaches gate while it is further than TARGET_DISTANCE
    3. Passing through - dron just tries to blindly run through the gat beacause camera might
                        not see gate when it is in its centre
    Uses PID from AcessController
"""


# TODO: It could be done smarter (maybe?)
class ApproachGate(BaseRCBehaviour):
    def __init__(
        self,
        name: str,
        target_distance: float = 1.0,
        pass_through_duration: float = 7.5,
        pass_through_pwm: int = 1650,
        target_label: str = "person",
    ):

        super().__init__(name=name, active_axes=["yaw", "heave", "surge"])

        self.vision_bb = self.attach_blackboard_client(
            name=self.name, namespace="vision"
        )
        self.vision_bb.register_key(
            key="detected_objects", access=py_trees.common.Access.READ
        )

        self.STATE_SEARCHING = "SEARCHING"
        self.STATE_CENTERING = "CENTERING"
        self.STATE_APPROACHING = "APPROACHING"
        self.STATE_PASSING_THROUGH = "PASSING_THROUGH"

        self.current_state = self.STATE_SEARCHING

        self.target_label = target_label
        self.TARGET_DISTANCE = target_distance
        self.PASS_THROUGH_DURATION = pass_through_duration
        self.PASS_THROUGH_PWM = pass_through_pwm
        self.pass_through_start_time = None

    def initialise(self):
        pass

    def update(self):
        if self.current_state == self.STATE_PASSING_THROUGH:
            return self._pass_through()

        detected_objects = (
            self.vision_bb.detected_objects
            if self.vision_bb.exists("detected_objects")
            else {}
        )

        if not detected_objects:
            self._stop_and_search()
            return py_trees.common.Status.RUNNING

        target = None
        for obj in detected_objects.values():
            if obj.label == self.target_label:
                target = obj
                break

        if target is None:
            self._stop_and_search()
            return py_trees.common.Status.RUNNING

        DEADBAND_ANGLE = 10.0

        error_yaw = target.cam_h_angle_deg
        error_heave = target.cam_v_angle_deg
        error_dist = (
            hypot(target.pos_x, target.pos_y, target.pos_z) - self.TARGET_DISTANCE
        )

        is_centered = (abs(error_yaw) < DEADBAND_ANGLE) and (
            abs(error_heave) < DEADBAND_ANGLE
        )

        self.current_state = (
            self.STATE_APPROACHING if is_centered else self.STATE_CENTERING
        )

        if self.current_state == self.STATE_CENTERING:
            self._send_single_pwm("surge", self.axis_controller.STOP_PWM)

            if abs(error_yaw) > DEADBAND_ANGLE:
                self._send_single_pwm(
                    "yaw", self.axis_controller.update("yaw", error_yaw)
                )
            else:
                self._send_single_pwm("yaw", self.axis_controller.STOP_PWM)
            if abs(error_heave) > DEADBAND_ANGLE:
                self._send_single_pwm(
                    "heave", self.axis_controller.update("heave", error_heave)
                )
            else:
                self._send_single_pwm("heave", self.axis_controller.STOP_PWM)

        elif self.current_state == self.STATE_APPROACHING:
            self._send_single_pwm("yaw", self.axis_controller.STOP_PWM)
            self._send_single_pwm("heave", self.axis_controller.STOP_PWM)

            if error_dist <= 0:
                return self._start_pass_through()

            self._send_single_pwm(
                "surge", self.axis_controller.update("surge", error_dist)
            )

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        super().terminate(new_status)
        self.axis_controller.reset_all()

    def _stop_and_search(self):
        self.current_state = self.STATE_SEARCHING
        self._send_single_pwm("surge", self.axis_controller.STOP_PWM)
        self._send_single_pwm("heave", self.axis_controller.STOP_PWM)
        self._send_single_pwm("yaw", 1550)

    def _start_pass_through(self):
        self.current_state = self.STATE_PASSING_THROUGH
        self.pass_through_start_time = time.time()
        return self._pass_through()

    def _pass_through(self):
        if time.time() - self.pass_through_start_time >= self.PASS_THROUGH_DURATION:
            self._send_single_pwm("surge", self.axis_controller.STOP_PWM)
            return py_trees.common.Status.SUCCESS

        self._send_single_pwm("surge", self.PASS_THROUGH_PWM)
        return py_trees.common.Status.RUNNING


"""
    This action tries to go near targeted depth
    Uses: Axis Controller

    NOTE / TO RESEARCH (not verified, see the issue about depth hold):
      * The missions run this in ALT_HOLD. In ALT_HOLD the Pixhawk holds depth
        itself and the heave channel is NOT thrust: centred (1500, within
        THR_DZ) = hold the current depth, off centre = climb / descend at a
        rate (up to PILOT_SPEED_UP / PILOT_SPEED_DN). So this PID outputs a
        climb-rate command on top of the Pixhawk's own depth loop (a cascade):
        our gains and the Pixhawk's (PSC_*Z*) have to be tuned together.
      * ArduSub can take a depth target directly in ALT_HOLD:
        SET_POSITION_TARGET_GLOBAL_INT with alt = depth (negative, metres),
        in mavros /mavros/setpoint_raw/global. Then the Pixhawk alone holds
        that depth and this PID may not be needed. Check it in the simulation.
      * current_depth is relative to the surface only after ZeroDepth ran
        (VFR_HUD altitude has the EKF origin altitude in it, see ZeroDepth).
"""


class DepthControl(BaseRCBehaviour):
    def __init__(self, name, target_depth):
        super().__init__(name=name, active_axes=["heave"])

        self.depth_bb = self.attach_blackboard_client(name=self.name, namespace="depth")
        self.depth_bb.register_key(
            key="current_depth", access=py_trees.common.Access.READ
        )

        self.target_depth = target_depth
        self.DEADBAND_DEPTH = 0.15

    def initialise(self):
        self.axis_controller.reset("depth")

    def update(self):
        if not self.depth_bb.exists("current_depth"):
            return py_trees.common.Status.RUNNING

        current_depth = self.depth_bb.current_depth
        depth_error = self.target_depth - current_depth

        if abs(depth_error) < self.DEADBAND_DEPTH:
            self._send_single_pwm("heave", self.axis_controller.STOP_PWM)
            return py_trees.common.Status.SUCCESS

        heave_pwm = self.axis_controller.update("depth", depth_error)
        self._send_single_pwm("heave", heave_pwm)
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        super().terminate(new_status)
        self.axis_controller.reset_all()


class ZeroDepth(py_trees.behaviour.Behaviour):
    """
    Purpose:
        Takes the depth reading at the surface as zero. ArduSub's VFR_HUD
        altitude (our depth source) is altitude above sea level = EKF origin
        altitude + depth, so with an EKF origin set the surface reads e.g.
        -2.53 m. Averages depth/raw_depth for sample_sec and stores it as
        depth/surface_offset; from then on BlackboardManager publishes
        current_depth = raw_depth - surface_offset.
        FAILURE if the vehicle is armed (it may already be underwater: the zero
        would be wrong) or if there is no depth after no_depth_sec.

    Usage:
        FIRST in a mission, disarmed, with the vehicle out of the water or
        floating at the surface (the same moment the simulation's zero is from).
        Example:
            ZeroDepth("Zero depth")
    """

    def __init__(self, name, sample_sec=1.0, no_depth_sec=5.0):
        super().__init__(name=name)
        self.depth_bb = self.attach_blackboard_client(name=self.name, namespace="depth")
        self.depth_bb.register_key(key="raw_depth", access=py_trees.common.Access.READ)
        self.depth_bb.register_key(
            key="surface_offset", access=py_trees.common.Access.WRITE
        )
        self.depth_bb.register_key(
            key="current_depth", access=py_trees.common.Access.WRITE
        )
        self.state_bb = self.attach_blackboard_client(name=self.name, namespace="state")
        self.state_bb.register_key(key="is_armed", access=py_trees.common.Access.READ)
        self.sample_sec = sample_sec
        self.no_depth_sec = no_depth_sec
        self.start_time = 0.0
        self.first_sample_time = None
        self.samples = []

    def initialise(self):
        self.start_time = time.monotonic()
        self.first_sample_time = None
        self.samples = []

    def update(self):
        if self.state_bb.exists("is_armed") and self.state_bb.is_armed:
            self.feedback_message = (
                "vehicle is armed: zero depth only at the surface, disarmed"
            )
            return py_trees.common.Status.FAILURE
        now = time.monotonic()
        if not self.depth_bb.exists("raw_depth"):
            if now - self.start_time >= self.no_depth_sec:
                self.feedback_message = f"no depth after {self.no_depth_sec:g} s (nothing on /mavros/vfr_hud)"
                return py_trees.common.Status.FAILURE
            return py_trees.common.Status.RUNNING
        if self.first_sample_time is None:
            self.first_sample_time = now
        self.samples.append(self.depth_bb.raw_depth)
        if now - self.first_sample_time < self.sample_sec:
            return py_trees.common.Status.RUNNING
        offset = sum(self.samples) / len(self.samples)
        self.depth_bb.surface_offset = offset
        self.depth_bb.current_depth = self.depth_bb.raw_depth - offset
        self.feedback_message = (
            f"surface reads {offset:.2f} m -> now 0.00 m "
            f"({len(self.samples)} samples, {min(self.samples):.2f}..{max(self.samples):.2f} m)"
        )
        return py_trees.common.Status.SUCCESS


class ReachDepth(BaseRCBehaviour):
    """
    Purpose:
        Goes to target_depth at a FIXED slow speed, from above or below:
        shallower than the target -> heave dive_pwm, deeper -> surface_pwm,
        within tolerance -> heave 1500 (in ALT_HOLD the Pixhawk then holds
        that depth) and SUCCESS.
        rise_only=True (surfacing): only goes up, SUCCESS as soon as it is at
        target_depth or shallower.
        FAILURE if not there after timeout_sec, or no depth at all after
        no_depth_sec (no /mavros/vfr_hud).

        Not a PID (DepthControl): near the target a PID asks for less than the
        ALT_HOLD dead zone around 1500 (THR_DZ), so the vehicle would just stop
        short. Fixed PWMs just outside the dead zone are slow and predictable.

    Usage:
        In ALT_HOLD, after arming. Depth is negative underwater.
        Example:
            ReachDepth("Reach -0.3 m", target_depth=-0.3, dive_pwm=1410, surface_pwm=1590)
            ReachDepth("Surface", target_depth=-0.2, dive_pwm=1410, surface_pwm=1590,
                       rise_only=True)
    """

    def __init__(
        self,
        name,
        target_depth,
        dive_pwm,
        surface_pwm,
        tolerance=0.1,
        timeout_sec=30.0,
        rise_only=False,
        no_depth_sec=5.0,
    ):
        super().__init__(name=name, active_axes=["heave"])
        self.depth_bb = self.attach_blackboard_client(name=self.name, namespace="depth")
        self.depth_bb.register_key(
            key="current_depth", access=py_trees.common.Access.READ
        )
        self.target_depth = target_depth
        self.dive_pwm = dive_pwm
        self.surface_pwm = surface_pwm
        self.tolerance = tolerance
        self.timeout_sec = timeout_sec
        self.rise_only = rise_only
        self.no_depth_sec = no_depth_sec
        self.start_time = 0.0
        self.sent = None

    def _depth(self):
        return (
            self.depth_bb.current_depth
            if self.depth_bb.exists("current_depth")
            else None
        )

    def _heave(self, pwm):
        if pwm != self.sent:  # only on change
            self._send_single_pwm("heave", pwm)
            self.sent = pwm

    def initialise(self):
        self.start_time = time.monotonic()
        self.sent = None
        depth = self._depth()
        self.logger.info(
            f"[{self.name}] depth now {'unknown' if depth is None else f'{depth:.2f} m'}, "
            f"target {self.target_depth:.2f} m"
        )

    def update(self):
        depth = self._depth()
        elapsed = time.monotonic() - self.start_time
        if depth is None:
            if elapsed >= self.no_depth_sec:
                self.feedback_message = f"no depth after {self.no_depth_sec:g} s (nothing on /mavros/vfr_hud)"
                return py_trees.common.Status.FAILURE
            return py_trees.common.Status.RUNNING
        if elapsed >= self.timeout_sec:
            self.feedback_message = (
                f"not at {self.target_depth:.2f} m after {self.timeout_sec:g} s, "
                f"depth {depth:.2f} m"
            )
            return py_trees.common.Status.FAILURE
        error = self.target_depth - depth  # negative: too shallow, go down
        there = error <= 0 if self.rise_only else abs(error) <= self.tolerance
        if there:
            self._heave(self.axis_controller.STOP_PWM)
            self.feedback_message = f"at {depth:.2f} m"
            return py_trees.common.Status.SUCCESS
        self._heave(self.dive_pwm if error < 0 else self.surface_pwm)
        self.feedback_message = f"{depth:.2f} m -> {self.target_depth:.2f} m"
        return py_trees.common.Status.RUNNING


class TurnBy(BaseRCBehaviour):
    """
    Purpose:
        Turns by angle_deg, closed loop on attitude/heading (IMU), in the
        direction given by clockwise: True = right, False = left (seen from
        above). angle_deg > 0, any size, also more than 180 or 360
        (e.g. 360 = one full circle).
        It counts how far it has already turned (each tick adds the change of
        heading since the last one), so the direction never flips at 180 and
        the 359 -> 0 wrap does not matter.
        Far from the end yaw = 1500 +/- fast_pwm, within slow_zone_deg of it
        1500 +/- slow_pwm (so it does not overshoot); past the end the sign
        flips and it turns back. SUCCESS within tolerance_deg.
        fast_pwm / slow_pwm are OFFSETS from 1500, not full PWMs.
        Yaw PWM above 1500 turns right.
        FAILURE if not there after timeout_sec, no heading at all after
        no_heading_sec (nothing on /mavros/imu/data), or the heading stops
        updating for stale_heading_sec (IMU lost during the turn).
        timeout_sec=None (default): proportional to the angle,
        TIMEOUT_MARGIN x the expected time (EXPECTED_SEC_PER_180 for 180 deg),
        at least MIN_TIMEOUT_SEC: 180 -> 20 s, 360 -> 40 s, 30 -> 10 s.
        Pass timeout_sec to set it by hand.
        The yaw PWM is sent every tick, so whatever else changed it is
        overwritten within one tick; terminate() (BaseRCBehaviour) sends 1500.

    Usage:
        In ALT_HOLD (the Pixhawk keeps the depth), after arming.
        Example:
            TurnBy("Turn 180", angle_deg=180, clockwise=True)
            TurnBy("Turn left 90", angle_deg=90, clockwise=False, fast_pwm=80, slow_pwm=50)
            TurnBy("Two circles", angle_deg=720, clockwise=True)
    """

    # ~2 s per 180 deg seen so far (fast_pwm 100); the timeout allows 10x that.
    EXPECTED_SEC_PER_180 = 2.0
    TIMEOUT_MARGIN = 10.0
    # Small angles: still time to start turning and to slow down at the end.
    MIN_TIMEOUT_SEC = 10.0

    def __init__(
        self,
        name: str,
        angle_deg,
        clockwise: bool,
        fast_pwm=100,
        slow_pwm=60,
        slow_zone_deg=20.0,
        tolerance_deg=5.0,
        timeout_sec=None,
        no_heading_sec=10.0,
        stale_heading_sec=1.0,
    ):
        super().__init__(name, ["yaw"])
        self.att_bb = self.attach_blackboard_client(name, namespace="attitude")
        self.att_bb.register_key(key="heading", access=py_trees.common.Access.READ)
        self.att_bb.register_key(key="stamp", access=py_trees.common.Access.READ)
        if angle_deg <= 0:
            raise ValueError(f"{name}: angle_deg={angle_deg} must be > 0 "
                             "(the direction is clockwise=True/False)")
        self.angle_deg = angle_deg
        self.clockwise = clockwise
        # Signed turn used inside: + = right (clockwise), - = left.
        self.turn = angle_deg if clockwise else -angle_deg
        self.direction = "clockwise" if clockwise else "counter-clockwise"
        self.fast_pwm = fast_pwm
        self.slow_pwm = slow_pwm
        self.slow_zone_deg = slow_zone_deg
        self.tolerance_deg = tolerance_deg
        if timeout_sec is None:
            expected = self.EXPECTED_SEC_PER_180 * angle_deg / 180.0
            timeout_sec = max(self.MIN_TIMEOUT_SEC, self.TIMEOUT_MARGIN * expected)
        self.timeout_sec = timeout_sec
        self.no_heading_sec = no_heading_sec
        self.stale_heading_sec = stale_heading_sec

    def initialise(self) -> None:
        self.start_time = time.monotonic()
        self.prev_heading = None  # heading in the last tick
        self.turned = 0.0  # degrees turned so far, + = right
        self.last_power = None  # only for logging a PWM change

    def update(self) -> py_trees.common.Status:
        elapsed = time.monotonic() - self.start_time

        if not self.att_bb.exists("heading"):
            if elapsed > self.no_heading_sec:
                self.feedback_message = (
                    f"no heading after {self.no_heading_sec:g} s (nothing on /mavros/imu/data)")
                return py_trees.common.Status.FAILURE
            return py_trees.common.Status.RUNNING

        # An old heading looks like "not turned yet" and would keep the yaw on.
        age = time.monotonic() - self.att_bb.get("stamp")
        if age > self.stale_heading_sec:
            self.feedback_message = (
                f"heading not updated for {age:.1f} s (/mavros/imu/data stopped)")
            return py_trees.common.Status.FAILURE

        heading = self.att_bb.get("heading")
        if self.prev_heading is None:
            self.logger.info(
                f"[{self.name}] heading {heading:.1f}, turn {self.angle_deg:g} {self.direction}, "
                f"timeout {self.timeout_sec:g} s")
        else:
            # Change since the last tick, -180..180: 350 -> 10 is +20 (right).
            # Fine as long as it turns less than 180 deg in one tick (100 ms).
            self.turned += wrap180(heading - self.prev_heading)
        self.prev_heading = heading

        remaining = self.turn - self.turned  # + = still to turn right

        if elapsed > self.timeout_sec:
            self.feedback_message = (
                f"timeout {self.timeout_sec:g} s, turned {self.turned:+.1f} of "
                f"{self.turn:+g}, heading {heading:.1f}")
            return py_trees.common.Status.FAILURE

        if abs(remaining) < self.tolerance_deg:
            self.feedback_message = (
                f"turned {self.turned:+.1f} of {self.turn:+g}, heading {heading:.1f}, "
                f"in {elapsed:.1f} s")
            return py_trees.common.Status.SUCCESS

        power = 1500
        orientation = 1

        if remaining < 0:
            orientation = -1

        if abs(remaining) > self.slow_zone_deg:
            power += self.fast_pwm * orientation
        else:
            power += self.slow_pwm * orientation

        self._send_single_pwm("yaw", power)

        if power != self.last_power:
            self.logger.info(f"[{self.name}] yaw {power} (still {remaining:+.1f})")
            self.last_power = power
        self.feedback_message = (
            f"turned {self.turned:+.1f} of {self.turn:+g}, heading {heading:.1f}, "
            f"yaw {power}")

        return py_trees.common.Status.RUNNING
