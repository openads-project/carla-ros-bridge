#!/usr/bin/env python

#
# Copyright (c) 2019 Intel Corporation
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
#
"""
Classes to handle Carla traffic participants
"""

import carla_common.transforms as trans

from carla_ros_bridge.actor import Actor
from carla_ros_bridge.perception_objects import create_object, flatten

from perception_msgs.msg import ObjectClassification
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker


class TrafficParticipant(Actor):

    """
    actor implementation details for traffic participant
    """

    def __init__(self, uid, name, parent, node, carla_actor):
        """
        Constructor

        :param uid: unique identifier for this object
        :type uid: int
        :param name: name identiying this object
        :type name: string
        :param parent: the parent of this
        :type parent: carla_ros_bridge.Parent
        :param node: node-handle
        :type node: CompatibleNode
        :param carla_actor: carla actor object
        :type carla_actor: carla.Actor
        """
        self.classification_age = 0
        self._object_info = None
        self._object_info_frame = None
        super(TrafficParticipant, self).__init__(uid=uid,
                                                 name=name,
                                                 parent=parent,
                                                 node=node,
                                                 carla_actor=carla_actor)

    def update(self, frame, timestamp):
        """
        Function (override) to update this object.

        On update vehicles send:
        - tf global frame
        - object message
        - marker message

        :return:
        """
        self.classification_age += 1
        super(TrafficParticipant, self).update(frame, timestamp)

    def get_object_info(self, frame=None):
        """
        Function to get the object of this traffic participant for object lists: a
        perception_msgs.msg.Object in carla_map with the HEXAMOTION state of its bounding box
        center.

        :param frame: the CARLA frame the object is requested for. The object of a frame is
            created once and shared by all object sensors that request it in this frame, so it
            must not be modified. Without a frame, a new object is created.
        :type frame: int
        :rtype: perception_msgs.msg.Object
        """
        if frame is not None and frame == self._object_info_frame:
            return self._object_info

        transform = self.carla_actor.get_transform()
        box = self.carla_actor.bounding_box
        # the bounding box center in CARLA's frame, then in ROS's
        matrix = transform.get_matrix()
        center = [row[0] * box.location.x + row[1] * box.location.y + row[2] * box.location.z +
                  row[3] for row in matrix[:3]]
        dimensions = (box.extent.x * 2.0, box.extent.y * 2.0, box.extent.z * 2.0)
        position, rpy = flatten((center[0], -center[1], center[2]),
                                trans.carla_rotation_to_RPY(transform.rotation), dimensions,
                                self.node.parameters['ignore_altitude'],
                                self.node.parameters['ignore_tilt'])
        twist = self.get_current_ros_twist()
        obj = create_object(self.get_id(), self.get_msg_header("carla_map"), position, rpy,
                            twist.linear, twist.angular, self.get_current_ros_accel().linear,
                            dimensions, self.get_classification())

        if frame is not None:
            self._object_info = obj
            self._object_info_frame = frame
        return obj

    def get_classification(self):  # pylint: disable=no-self-use
        """
        Function to get the object classification, a perception_msgs.msg.ObjectClassification
        type (overridden in subclasses)
        """
        return ObjectClassification.UNCLASSIFIED

    def get_marker_color(self):  # pylint: disable=no-self-use
        """
        Function (override) to return the color for marker messages.

        :return: default color used by traffic participants
        :rtpye : std_msgs.msg.ColorRGBA
        """
        color = ColorRGBA()
        color.r = 0.
        color.g = 0.
        color.b = 255.
        return color

    def get_marker_pose(self):
        """
        Function to return the pose for traffic participants.

        :return: the pose of the traffic participant.
        :rtype: geometry_msgs.msg.Pose
        """
        return trans.carla_transform_to_ros_pose(self.carla_actor.get_transform())

    def get_marker(self, timestamp=None):
        """
        Helper function to create a ROS visualization_msgs.msg.Marker for the actor

        :return:
        visualization_msgs.msg.Marker
        """
        marker = Marker(header=self.get_msg_header(frame_id="carla_map", timestamp=timestamp))
        marker.color = self.get_marker_color()
        marker.color.a = 0.3
        marker.id = self.get_id()
        marker.type = Marker.CUBE

        marker.pose = self.get_marker_pose()
        marker.scale.x = self.carla_actor.bounding_box.extent.x * 2.0
        marker.scale.y = self.carla_actor.bounding_box.extent.y * 2.0
        marker.scale.z = self.carla_actor.bounding_box.extent.z * 2.0
        return marker
