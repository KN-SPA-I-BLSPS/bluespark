"""
File: angles.py
Purpose: Orientation helpers for the autonomy.

Conventions (degrees everywhere):
    heading  compass style, like VFR_HUD and QGroundControl: 0 = magnetic north,
             grows CLOCKWISE seen from above (turning right), range 0..360.
             /mavros/imu/data gives yaw the ROS (ENU) way instead: 0 = east,
             grows counter-clockwise; enu_yaw_to_heading converts it.
    roll, pitch  as computed from the /mavros/imu/data quaternion (ROS body frame).

Use heading_error() for "how far still to turn": it handles the 359 -> 0 wrap.
"""

import math


def euler_deg(q):
    """Roll, pitch, yaw in degrees from a geometry_msgs Quaternion (ZYX order)."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def enu_yaw_to_heading(yaw_enu_deg):
    """ROS yaw (0 = east, counter-clockwise) -> compass heading (0 = north, clockwise)."""
    return (90.0 - yaw_enu_deg) % 360.0


def wrap180(angle_deg):
    """Angle folded into -180..180."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def heading_error(target_deg, current_deg):
    """Shortest turn from current to target heading, -180..180.

    Positive = turn right (clockwise), negative = turn left.
    """
    return wrap180(target_deg - current_deg)
