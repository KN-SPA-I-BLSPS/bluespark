import struct

import py_trees
from mavros_msgs.msg import Mavlink, OverrideRCIn, State
from mavros_msgs.srv import MessageInterval
from rclpy.qos import QoSProfile, ReliabilityPolicy

from bluespark_interfaces.msg import DetectedObjectArray

GRAVITY = 9.80665  # m/s^2
STANDARD_ATMOSPHERE_PA = 101325.0  # only a start value, ZeroDepth corrects it
PRESSURE_RATE_HZ = 10.0  # asked from the Pixhawk for the depth's pressure message
# MAVLink ids: SCALED_PRESSURE = baro 0, SCALED_PRESSURE2 = baro 1, ...3 = baro 2
PRESSURE_MSG_IDS = {"SCALED_PRESSURE": 29, "SCALED_PRESSURE2": 137, "SCALED_PRESSURE3": 143}


def scaled_pressure_pa(payload64):
    """press_abs of a SCALED_PRESSURE* message, in Pa.

    Payload: uint32 time_boot_ms, float press_abs (hPa), float press_diff, ...
    little-endian; MAVLink 2 cuts trailing zero bytes, so pad it.
    """
    raw = struct.pack(f"<{len(payload64)}Q", *payload64).ljust(8, b"\0")
    return struct.unpack_from("<f", raw, 4)[0] * 100.0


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

        ### DepthBlackboard (Negative: -10 m = 10 m underwater)
        self.depth_bb = py_trees.blackboard.Client(name="DepthManager", namespace="depth")
        for key in ("current_depth", "raw_depth", "surface_offset"):
            self.depth_bb.register_key(key=key, access=py_trees.common.Access.WRITE)
        # Depth straight from the depth sensor's (Bar30) pressure, not from
        # VFR_HUD: ArduSub's VFR_HUD altitude is EKF origin altitude + depth
        # and just 0 while no EKF origin is set, so it is not a depth reading.
        # mavros only has SCALED_PRESSURE (baro 0) as a topic, and on a
        # Pixhawk baro 0 is the internal one (air in the hull). The Bar30 is
        # the next baro: SCALED_PRESSURE2. So the MAVLink message is read
        # from mavros' raw stream (/uas1/mavlink_source) and decoded here.
        #   raw_depth       -(pressure - 1 atm) / (density * g)
        #   surface_offset  raw_depth at the surface, measured by the ZeroDepth
        #                   behaviour at the start of a mission (0 until then):
        #                   takes out the weather (air pressure) and where the
        #                   sensor sits on the vehicle
        #   current_depth   raw_depth - surface_offset: what behaviours use
        # ROS parameters of the mission node (./bs mission X --ros-args -p ...):
        #   depth_pressure_msg  SCALED_PRESSURE2 (default), SCALED_PRESSURE or
        #                       SCALED_PRESSURE3: which baro is the Bar30
        #   water_density       kg/m^3, 997 fresh water (pool), 1025 sea
        msg_name = self._param("depth_pressure_msg", "SCALED_PRESSURE2")
        if msg_name not in PRESSURE_MSG_IDS:
            raise ValueError(f"depth_pressure_msg:={msg_name!r} must be one of "
                             f"{', '.join(PRESSURE_MSG_IDS)}")
        self.depth_msgid = PRESSURE_MSG_IDS[msg_name]
        self.pa_per_metre = float(self._param("water_density", 997.0)) * GRAVITY
        self.node.get_logger().info(
            f"Depth from {msg_name} (Bar30 pressure) on /uas1/mavlink_source, "
            f"water density {self.pa_per_metre / GRAVITY:g} kg/m^3")
        self.depth_bb.surface_offset = 0.0
        self.depth_sub = self.node.create_subscription(
            Mavlink,
            '/uas1/mavlink_source',
            self._mavlink_callback,
            # ALL MAVLink messages pass here (~100-200/s), the pressure only a
            # few times a second: a short queue would drop it.
            QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        # ArduSub sends the pressure messages at its RAW_SENS stream rate (2 Hz
        # in the simulation): too coarse for depth. Ask for PRESSURE_RATE_HZ
        # (once, retried every second until mavros answers).
        self.rate_client = self.node.create_client(MessageInterval, '/mavros/set_message_interval')
        self.rate_future = None
        self.rate_timer = self.node.create_timer(1.0, self._request_pressure_rate)

        ### ControlBlackboard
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


    def _param(self, name, default):
        if not self.node.has_parameter(name):
            self.node.declare_parameter(name, default)
        return self.node.get_parameter(name).value

    def _request_pressure_rate(self):
        if self.rate_future is not None and self.rate_future.done():
            result = self.rate_future.result()
            if result is not None and result.success:
                self.rate_timer.cancel()
                return
            self.rate_future = None  # refused / failed: try again
        if self.rate_future is None and self.rate_client.service_is_ready():
            self.rate_future = self.rate_client.call_async(MessageInterval.Request(
                message_id=self.depth_msgid, message_rate=PRESSURE_RATE_HZ))

    def _mavlink_callback(self, msg):
        if msg.msgid != self.depth_msgid:
            return
        pressure = scaled_pressure_pa(msg.payload64)
        if pressure <= 0.0:  # 0 = that baro does not exist / no data
            return
        raw_depth = -(pressure - STANDARD_ATMOSPHERE_PA) / self.pa_per_metre
        self.depth_bb.raw_depth = raw_depth
        self.depth_bb.current_depth = raw_depth - self.depth_bb.surface_offset

    def _vision_callback(self, msg):
        detected_dict = {obj.label: obj for obj in msg.objects}
        self.vision_bb.set("detected_objects", detected_dict)

    def _mavros_callback(self, msg):
        self.state_bb.set("is_armed", msg.armed)
        self.state_bb.set("flight_mode", msg.mode)