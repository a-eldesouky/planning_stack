#!/usr/bin/env python3
"""Boxes for RViz in presentation recordings (see present.sh).

Publishes /presentation/objects (MarkerArray): every object the stack perceives
(/carla/ego_vehicle/objects) as an orange box, and the ego as a blue box, so RViz shows
what the planners react to next to the lanes and paths.

Usage: present_objects.py [ego_length ego_width]
"""
import sys

import rclpy
from derived_object_msgs.msg import ObjectArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

EGO_L = float(sys.argv[1]) if len(sys.argv) > 1 else 4.51
EGO_W = float(sys.argv[2]) if len(sys.argv) > 2 else 2.01


def box(mid, ns, pose, size, rgba, frame="map"):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, mid, Marker.CUBE, Marker.ADD
    m.pose = pose
    m.scale.x, m.scale.y, m.scale.z = size
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    m.lifetime.nanosec = 300_000_000
    return m


class Boxes(Node):
    def __init__(self):
        super().__init__("presentation_objects")
        self.pub = self.create_publisher(MarkerArray, "/presentation/objects", 10)
        self.create_subscription(ObjectArray, "/carla/ego_vehicle/objects", self.on_objects, 10)
        self.create_subscription(Odometry, "/carla/ego_vehicle/odometry", self.on_odom, 10)

    def on_objects(self, msg):
        arr = MarkerArray()
        for o in msg.objects:
            d = list(o.shape.dimensions) + [1.5, 1.5, 1.5]
            arr.markers.append(box(o.id, "objects", o.pose, (d[0], d[1], d[2]),
                                   (1.0, 0.55, 0.1, 0.85)))
        self.pub.publish(arr)

    def on_odom(self, msg):
        pose = msg.pose.pose
        pose.position.z += 0.75
        arr = MarkerArray()
        arr.markers.append(box(0, "ego", pose, (EGO_L, EGO_W, 1.5), (0.2, 0.5, 1.0, 0.9)))
        self.pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(Boxes())


if __name__ == "__main__":
    main()
