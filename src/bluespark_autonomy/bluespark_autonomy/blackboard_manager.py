import time

import py_trees
from mavros_msgs.msg import OverrideRCIn, State, VfrHud
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from bluespark_autonomy.angles import enu_yaw_to_heading, euler_deg
from bluespark_interfaces.msg import DetectedObjectArray


# TODO: Import the specific message type for depth data when available in bluespark_navigation
# 
# TODO: Find all the data we can get from our sensors and add them to our blackboard manager
# 
# THINGS TO ADD:
# - Azimuths for all dofs 
class BlackboardManager:
    """
    Purpose:
        The primary memory (Blackboard) manager for the entire behavior tree.
        This is the ONLY class permitted to have WRITE access for sensor data
        (one exception: ZeroDepth writes depth/surface_offset, the calibration,
        and corrects depth/current_depth once when it sets it).
        It acts as a bridge between asynchronous ROS 2 callbacks and the synchronous
        py_trees execution, preventing race conditions.

    Usage:
        Instantiate this class once in the main autonomy node before creating the tree.
        Pass the main ROS 2 node reference to it.
        Example:
            bb_manager = BlackboardManager(node)
    """

    def __init__(self, node):
        self.node = node

        ### Vision Blackboard
        self.vision_bb = py_trees.blackboard.Client(name="VisionManager", namespace="vision")
        self.vision_bb.register_key(
            key="detected_objects",
            access=py_trees.common.Access.WRITE
        )
        self.vision_bb.detected_objects = {}
        self.vision_sub = self.node.create_subscription(
            DetectedObjectArray,
            '/front/detected_objects',
            self._vision_callback,
            10
        )

        ### Mavros Blackboard
        self.state_bb = py_trees.blackboard.Client(name="StateBridge", namespace="state")
        self.state_bb.register_key(
            key="is_armed",
            access=py_trees.common.Access.WRITE
        )
        self.state_bb.register_key(
            key="flight_mode",
            access=py_trees.common.Access.WRITE
        )

        self.state_bb.is_armed = False
        self.state_bb.flight_mode = "UNKNOWN"
        self.mavros_sub = self.node.create_subscription(
            State,
            '/mavros/state',
            self._mavros_callback,
            10
        )

        ### DepthBlackboard (Negative altitude: -10m = 10m underwater)
        self.depth_bb = py_trees.blackboard.Client(name="DepthManager", namespace="depth")
        for key in ("current_depth", "raw_depth", "surface_offset"):
            self.depth_bb.register_key(key=key, access=py_trees.common.Access.WRITE)
        # The Pixhawk's depth, from VFR_HUD altitude. In ArduSub that is NOT
        # plain depth but altitude above sea level: EKF origin altitude + depth.
        # With an EKF origin set (GCS / companion / GPS) the surface reads e.g.
        # -2.53 m instead of ~0 (the simulation has origin 0, so there it is fine).
        #   raw_depth       VFR_HUD altitude as received
        #   surface_offset  raw_depth at the surface, measured by the ZeroDepth
        #                   behaviour at the start of a mission (0 until then)
        #   current_depth   raw_depth - surface_offset: what behaviours use
        self.depth_bb.surface_offset = 0.0
        self.depth_sub = self.node.create_subscription(
            VfrHud,
            '/mavros/vfr_hud',
            self._depth_callback,
            qos_profile_sensor_data
        )

        ### AttitudeBlackboard (degrees, conventions in angles.py)
        #   heading  compass: 0 = north, grows clockwise (turning right), 0..360
        #   roll, pitch
        #   stamp    time.monotonic() of the last message, to notice a dead IMU
        # From /mavros/imu/data (EKF attitude), not VFR_HUD heading: same angle,
        # but VFR_HUD truncates to whole degrees and has no roll / pitch.
        # Not written until the first message: check exists("heading") first.
        self.attitude_bb = py_trees.blackboard.Client(name="AttitudeManager", namespace="attitude")
        for key in ("heading", "roll", "pitch", "stamp"):
            self.attitude_bb.register_key(key=key, access=py_trees.common.Access.WRITE)
        self.imu_sub = self.node.create_subscription(
            Imu,
            '/mavros/imu/data',
            self._imu_callback,
            qos_profile_sensor_data
        )

        ### ControlBlackboard
        # NOTE: control/current_yaw is the yaw PWM last sent (RC override),
        # NOT an angle. The yaw angle is attitude/heading.
        self.control_bb = py_trees.blackboard.Client(name="ControlManager", namespace="control")
        for axis in ["pitch", "roll", "heave", "yaw", "surge", "sway"]:
            self.control_bb.register_key(
                key=f"current_{axis}",
                access=py_trees.common.Access.WRITE
            )
            self.control_bb.set(f"current_{axis}", 1500)

        self.rc_sub = self.node.create_subscription(
            OverrideRCIn,
            '/mavros/rc/override',
            self._rc_override_callback,
            10
        )

    def _rc_override_callback(self, msg):
        if len(msg.channels) >= 6:
            self.control_bb.current_pitch = msg.channels[0]
            self.control_bb.current_roll = msg.channels[1]
            self.control_bb.current_heave = msg.channels[2]
            self.control_bb.current_yaw = msg.channels[3]
            self.control_bb.current_surge = msg.channels[4]
            self.control_bb.current_sway = msg.channels[5]


    def _depth_callback(self, msg):
        self.depth_bb.raw_depth = msg.altitude
        self.depth_bb.current_depth = msg.altitude - self.depth_bb.surface_offset

    def _imu_callback(self, msg):
        roll, pitch, yaw_enu = euler_deg(msg.orientation)
        self.attitude_bb.roll = roll
        self.attitude_bb.pitch = pitch
        self.attitude_bb.heading = enu_yaw_to_heading(yaw_enu)
        self.attitude_bb.stamp = time.monotonic()

    def _vision_callback(self, msg):
        detected_dict = {obj.label: obj for obj in msg.objects}
        self.vision_bb.set("detected_objects", detected_dict)

    def _mavros_callback(self, msg):
        self.state_bb.set("is_armed", msg.armed)
        self.state_bb.set("flight_mode", msg.mode)