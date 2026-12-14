#!/usr/bin/env python3
"""/scan -> /scan_filtered without the beams that hit the fork or the crate on it (Event 3).

localization_node would take them for a wall just in front of the robot."""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

# The fork and a carried crate, with 2 cm around them (robot frame, m)
X, Y = (0.03, 0.22), 0.08


def mount_of(tf, frame):
    """Where the lidar sits on the robot: (x, y, yaw), or None before the TF is there."""
    try:
        t = tf.lookup_transform('base_footprint', frame, rclpy.time.Time()).transform
    except TransformException:
        return None
    return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)


def points(msg, mount):
    """(ranges, x, y) of a scan's beams in the robot's frame."""
    r = np.array(msg.ranges, dtype=float)
    a = mount[2] + msg.angle_min + np.arange(len(r)) * msg.angle_increment
    return r, mount[0] + r * np.cos(a), mount[1] + r * np.sin(a)


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.mount = None
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

    def on_scan(self, msg):
        if self.mount is None:
            self.mount = mount_of(self.tf, msg.header.frame_id)
            if self.mount is None:
                return
        r, x, y = points(msg, self.mount)
        r[(x > X[0]) & (x < X[1]) & (np.abs(y) < Y)] = math.inf
        msg.ranges = r.tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
