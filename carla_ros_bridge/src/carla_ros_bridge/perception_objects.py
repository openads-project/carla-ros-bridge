#!/usr/bin/env python
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
#
"""
perception_msgs objects of the object sensors: traffic participants and static vehicles as
HEXAMOTION states of their bounding box centers
"""

import math

import perception_msgs_utils as pmu
from perception_msgs.msg import HEXAMOTION, Object, ObjectClassification, ObjectReferencePoint


def create_object(object_id, header, position, rpy, velocity, angular_velocity, acceleration,
                  dimensions, classification):
    """
    Create an object of an object list: a HEXAMOTION state of the bounding box center, its
    classification with probability 1 and existence probability 1 (the source is CARLA). The
    covariance stays unset.

    :param object_id: the object's id
    :param header: header of the object's state (frame and stamp)
    :param position: (x, y, z) of the bounding box center in the header frame [m]
    :param rpy: (roll, pitch, yaw) in the header frame [rad]
    :param velocity: velocity in the header frame [m/s]
    :type velocity: geometry_msgs.msg.Vector3
    :param angular_velocity: roll, pitch and yaw rate [rad/s]
    :type angular_velocity: geometry_msgs.msg.Vector3
    :param acceleration: acceleration in the header frame [m/s^2]
    :type acceleration: geometry_msgs.msg.Vector3
    :param dimensions: (length, width, height) [m]
    :param classification: a perception_msgs.msg.ObjectClassification type
    :rtype: perception_msgs.msg.Object
    """
    obj = Object(id=object_id, existence_probability=1.0)
    pmu.initialize_state(obj, HEXAMOTION.MODEL_ID)
    obj.state.header = header
    roll, pitch, yaw = rpy
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    state = [0.0] * HEXAMOTION.CONTINUOUS_STATE_SIZE
    state[HEXAMOTION.X], state[HEXAMOTION.Y], state[HEXAMOTION.Z] = position
    # velocity and acceleration in the object frame: the header frame turned by the yaw
    state[HEXAMOTION.VEL_LON] = velocity.x * cos_yaw + velocity.y * sin_yaw
    state[HEXAMOTION.VEL_LAT] = -velocity.x * sin_yaw + velocity.y * cos_yaw
    state[HEXAMOTION.ACC_LON] = acceleration.x * cos_yaw + acceleration.y * sin_yaw
    state[HEXAMOTION.ACC_LAT] = -acceleration.x * sin_yaw + acceleration.y * cos_yaw
    state[HEXAMOTION.ROLL], state[HEXAMOTION.PITCH], state[HEXAMOTION.YAW] = roll, pitch, yaw
    state[HEXAMOTION.ROLL_RATE] = angular_velocity.x
    state[HEXAMOTION.PITCH_RATE] = angular_velocity.y
    state[HEXAMOTION.YAW_RATE] = angular_velocity.z
    state[HEXAMOTION.LENGTH], state[HEXAMOTION.WIDTH], state[HEXAMOTION.HEIGHT] = dimensions
    pmu.set_continuous_state(obj, state)
    obj.state.classifications = [ObjectClassification(type=classification, probability=1.0)]
    obj.state.reference_point = ObjectReferencePoint(value=ObjectReferencePoint.GEOMETRIC_CENTER)
    return obj


def flatten(position, rpy, dimensions, ignore_altitude, ignore_tilt):
    """
    Apply the bridge parameters ignore_altitude (the box stands on z = 0) and ignore_tilt
    (no roll and pitch) to a box.

    :return: (position, rpy)
    """
    if ignore_altitude:
        position = (position[0], position[1], dimensions[2] / 2.0)
    if ignore_tilt:
        rpy = (0.0, 0.0, rpy[2])
    return position, rpy
