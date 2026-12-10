#!/usr/bin/env python3
"""Survey AprilTag map-frame positions while SLAM is publishing map->odom->base."""
import math
import os
import yaml
import rclpy
from rclpy.node import Node
from apriltag_msgs.msg import AprilTagDetectionArray
from tf2_ros import Buffer, TransformListener, TransformException


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def rotate_xy(x, y, q):
    # Rotate a planar point by quaternion yaw.
    yaw = yaw_from_quaternion(q)
    return (math.cos(yaw)*x - math.sin(yaw)*y,
            math.sin(yaw)*x + math.cos(yaw)*y)


class TagMapper(Node):
    def __init__(self):
        super().__init__('mbot_tag_mapper')
        self.declare_parameter('tag_topic', '/detections')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('output_file', '')
        self.declare_parameter('target_ids', [1, 2, 3, 4, 5, 6, 7, 8, 9, 10])
        self.declare_parameter('min_observations', 5)
        self.topic = self.get_parameter('tag_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.output_file = self.get_parameter('output_file').value
        self.target_ids = set(int(x) for x in self.get_parameter('target_ids').value)
        self.min_obs = int(self.get_parameter('min_observations').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.samples = {}
        self.create_subscription(AprilTagDetectionArray, self.topic, self.cb, 10)
        self.get_logger().info(
            f'Surveying tags on {self.topic}; Ctrl-C saves positions to {self.output_file}')

    def cb(self, msg):
        for det in msg.detections:
            tag_id = int(det.id)
            if tag_id not in self.target_ids:
                continue
            pose_stamped = det.pose
            frame = pose_stamped.header.frame_id
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.map_frame, frame, rclpy.time.Time())
            except TransformException:
                continue
            p = pose_stamped.pose.pose
            q = tf.transform.rotation
            rx, ry = rotate_xy(p.position.x, p.position.y, q)
            x = tf.transform.translation.x + rx
            y = tf.transform.translation.y + ry
            yaw = yaw_from_quaternion(q) + yaw_from_quaternion(p.orientation)
            self.samples.setdefault(tag_id, []).append((x, y, yaw))
            # Bound memory; discard old samples once a large set is accumulated.
            self.samples[tag_id] = self.samples[tag_id][-100:]

    def save(self):
        if not self.output_file:
            self.get_logger().error('output_file parameter is required; no file saved')
            return
        tags = []
        for tag_id, samples in sorted(self.samples.items()):
            if len(samples) < self.min_obs:
                self.get_logger().warn(
                    f'Tag {tag_id}: only {len(samples)} observations; need {self.min_obs}')
                continue
            x = sum(s[0] for s in samples) / len(samples)
            y = sum(s[1] for s in samples) / len(samples)
            # Circular mean for yaw.
            yaw = math.atan2(sum(math.sin(s[2]) for s in samples),
                             sum(math.cos(s[2]) for s in samples))
            tags.append({'id': int(tag_id), 'x': float(x), 'y': float(y),
                         'yaw': float(yaw), 'observations': len(samples)})
        os.makedirs(os.path.dirname(os.path.abspath(self.output_file)), exist_ok=True)
        with open(self.output_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'tags': tags}, f, sort_keys=False)
        self.get_logger().info(f'Saved {len(tags)} surveyed tag poses to {self.output_file}')


def main(args=None):
    rclpy.init(args=args)
    node = TagMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
