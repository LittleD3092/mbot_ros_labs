#!/usr/bin/env python3
"""Fake MBot: stands in for the real robot + mbot_bringup so the exploration
stack (slam_node, navigation_node, controller_node, exploration_node) can run
unchanged on a laptop.

It drives a ground-truth robot around a saved maze map using /cmd_vel and
publishes what the real robot publishes:

  /odom                  nav_msgs/Odometry   odom -> base_footprint (with drift)
  /tf                    odom -> base_footprint
  /tf_static             base_footprint -> base_link -> lidar_link, base_link -> camera
                         (same as the real URDF)
  /scan                  sensor_msgs/LaserScan in lidar_link, 1080 rays, 10 Hz

With tags_yaml (tag boxes, see fake_camera.py), also what the camera + apriltag_ros publish:

  /detections            apriltag_msgs/AprilTagDetectionArray, 10 Hz
  /tf                    camera -> tagCustom48h12:<id>, for each tag read

The boxes are solid for the robot's body (BUMP ... hit box 1/2) but, as on the real robot,
below the lidar: they are not in /scan.

The real lidar is mounted rotated 180 deg (lidar_link yaw = pi) and its scan
angles are in that frame; the fake one does the same, so slam_node sees data
laid out exactly as on the robot.

Extra topics for checking your work (not on the real robot):

  /sim/true_pose         geometry_msgs/PoseStamped  ground truth, in SLAM's "map" frame (the start,
                         or frame_x/frame_y/frame_theta)
  /sim/true_path         nav_msgs/Path              ground-truth trajectory
  /sim/world_map         nav_msgs/OccupancyGrid     the real maze, in SLAM's "map" frame
  /sim/boxes             visualization_msgs/MarkerArray  tag boxes (tag faces green while the
                         camera reads them) and the camera's field of view, with tags_yaml

SLAM's map frame starts where the robot starts, so the ground truth is
published relative to the start pose. If SLAM is working, /map lines up with
/sim/world_map and /sim/true_path with SLAM's /estimated_path.

Run (from the workspace root, inside the container):
  python3 sim/fake_mbot.py
  python3 sim/fake_mbot.py --ros-args -p map_yaml:=mbot_nav/maps/maze2.yaml
  python3 sim/fake_mbot.py --ros-args -p map_yaml:=sim/worlds/event2.yaml -p tags_yaml:=sim/worlds/event2_boxes.yaml
"""

import collections
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

try:
    import numpy as np
    import yaml  # noqa: F401  (used by World)
except ImportError as e:
    sys.exit(f'[fake_mbot] Missing Python module: {e.name}. '
             f'Install it with: sudo apt install python3-{e.name}')

import rclpy
from rclpy.time import Time
import rclpy.duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist, TransformStamped, PoseStamped, Point
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from fake_mbot_core import World, DiffDrive, wrap
import fake_camera

DEFAULT_MAP = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'mbot_nav', 'maps', 'maze1.yaml'))

# Measured from the real robot (mbot_rosbags/slam_test, /tf_static and /scan).
BASE_LINK_Z = 0.042
LIDAR_Z = 0.14179
LIDAR_YAW = math.pi
SCAN_RAYS = 1080
RANGE_MIN, RANGE_MAX = 0.05, 12.0


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FakeMBot(Node):
    def __init__(self):
        super().__init__('fake_mbot')

        p = self.declare_parameter
        map_yaml = p('map_yaml', DEFAULT_MAP).value
        start = (p('start_x', 0.0).value, p('start_y', 0.0).value, p('start_theta', 0.0).value)
        self.radius = p('robot_radius', 0.10).value
        fork = p('fork', False).value                         # also collide with the forklift (FORK_POINTS)
        self.range_noise = p('range_noise', 0.01).value          # m, 1-sigma
        self.dropout = p('scan_dropout', 0.03).value             # fraction of rays returned as inf
        odom_v_noise = p('odom_v_noise', 0.02).value             # relative, 1-sigma
        odom_w_noise = p('odom_w_noise', 0.02).value
        gyro_bias = p('gyro_bias', 0.0).value                    # rad/s, 1-sigma; see DiffDrive
        max_v = p('max_v', 0.8).value
        max_w = p('max_w', 4.0).value
        max_accel = p('max_accel', 1.5).value                    # m/s^2
        max_alpha = p('max_alpha', 8.0).value                    # rad/s^2
        self.cmd_timeout = p('cmd_timeout', 0.5).value           # s without /cmd_vel -> stop
        self.physics_hz = p('physics_rate', 50.0).value
        self.odom_every = max(1, round(self.physics_hz / p('odom_rate', 25.0).value))
        self.scan_every = max(1, round(self.physics_hz / p('scan_rate', 10.0).value))
        seed = p('seed', -1).value
        unknown_is_wall = p('unknown_is_wall', True).value
        tags_yaml = p('tags_yaml', '').value                     # tag boxes (fake_camera.py); '' = none
        # Real lidar: one sweep takes time, so while the robot moves each ray is measured
        # from a slightly different pose. slam_node deskews for that, so an instantaneous
        # scan (lidar_sweep False) gets "corrected" into a distorted one.
        self.lidar_sweep = p('lidar_sweep', True).value
        # Sweep duration, measured on the real robot (mbot_rosbags/slam_test /scan:
        # time_increment 7.546e-5 s x 1079 = 0.0814 s, scans every ~0.098 s).
        self.sweep_time = p('lidar_sweep_time', 0.0814).value

        if not os.path.isabs(map_yaml) and not os.path.exists(map_yaml):
            alt = os.path.join(os.path.dirname(DEFAULT_MAP), map_yaml)
            map_yaml = alt if os.path.exists(alt) else map_yaml
        if not os.path.exists(map_yaml):
            raise SystemExit(f'[fake_mbot] map_yaml not found: {map_yaml}')

        self.world = World(map_yaml, unknown_is_wall=unknown_is_wall)
        self.boxes = fake_camera.load_boxes(tags_yaml)
        self.solid = fake_camera.SolidBoxes(self.world, self.boxes)   # what the body bumps into
        sx, sy, sth = start
        if not bool(self.world.is_free(sx, sy)) or self.solid.collides(sx, sy, self.radius):
            raise SystemExit(
                f'[fake_mbot] Start pose ({sx:.2f}, {sy:.2f}) is not in free space with '
                f'{self.radius:.2f} m clearance in {map_yaml}. Pick another with '
                f'-p start_x:=... -p start_y:=... (map frame of that YAML).')

        self.rng = np.random.default_rng(None if seed < 0 else seed)
        self.robot = DiffDrive(sx, sy, sth, max_v, max_w, max_accel, max_alpha,
                               odom_v_noise, odom_w_noise, self.rng, gyro_bias)
        self.robot.fork = fork
        # The "map" frame for the truth topics: the start, where SLAM's map begins. Level 3 starts
        # elsewhere on a Level 1 map: frame_* = the Level 1 start.
        frame = [p(f'frame_{k}', float('nan')).value for k in ('x', 'y', 'theta')]
        self.start = start if any(math.isnan(v) for v in frame) else tuple(frame)

        n = SCAN_RAYS
        self.angle_min, self.angle_max = -math.pi, math.pi
        self.angle_inc = (self.angle_max - self.angle_min) / (n - 1)
        self.scan_angles = self.angle_min + np.arange(n) * self.angle_inc

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.true_pose_pub = self.create_publisher(PoseStamped, '/sim/true_pose', 10)
        self.true_path_pub = self.create_publisher(Path, '/sim/true_path', 10)
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.world_map_pub = self.create_publisher(OccupancyGrid, '/sim/world_map', latched)
        if self.boxes:
            from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
            self.det_types = (AprilTagDetection, AprilTagDetectionArray)
            self.det_pub = self.create_publisher(AprilTagDetectionArray, '/detections', 10)
            self.boxes_pub = self.create_publisher(MarkerArray, '/sim/boxes', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.last_cmd_time = None

        self.true_path = Path()
        self.true_path.header.frame_id = 'map'
        self.step_count = 0
        self.last_step_wall = time.monotonic()
        self.bump_count = 0
        # True poses (ROS time s, x, y, theta) over the last scan periods, for the sweep
        self.pose_hist = collections.deque(maxlen=2 * self.scan_every + 2)

        self.publish_static_tf()
        self.publish_world_map()
        self.timer = self.create_timer(1.0 / self.physics_hz, self.on_step)

        self.get_logger().info(
            f'Fake MBot up: map {os.path.relpath(map_yaml)}, start ({sx:.2f}, {sy:.2f}, '
            f'{math.degrees(sth):.0f} deg), radius {self.radius:.2f} m'
            f'{" + forklift" if fork else ""}'
            f'{f", {len(self.boxes)} tag boxes" if self.boxes else ""}. Listening on /cmd_vel.')

    # ---------------------------------------------------------------- inputs
    def on_cmd_vel(self, msg):
        self.robot.set_cmd(msg.linear.x, msg.angular.z)
        self.last_cmd_time = time.monotonic()

    # ------------------------------------------------------------ simulation
    def on_step(self):
        now_wall = time.monotonic()
        dt = min(now_wall - self.last_step_wall, 0.1)  # don't jump after a stall
        self.last_step_wall = now_wall
        if dt <= 0.0:
            return

        if self.last_cmd_time is not None and now_wall - self.last_cmd_time > self.cmd_timeout:
            self.robot.set_cmd(0.0, 0.0)

        self.robot.step(dt, self.solid, self.radius)
        if self.robot.bumped:
            self.bump_count += 1
            near = self.solid.boxes_touching(self.robot.x, self.robot.y, self.radius + 0.02)
            what = 'box ' + ', '.join(near) if near else 'a wall'
            self.get_logger().warn(
                f'BUMP: robot ({self.robot.bumped_part}) hit {what} at true pose {self.true_in_start_frame_str()} '
                f'(total {self.bump_count} physics steps in contact). '
                f'Planner clearance or controller tracking is too tight.',
                throttle_duration_sec=1.0)

        self.step_count += 1
        now = self.get_clock().now()
        stamp = now.to_msg()
        r = self.robot
        self.pose_hist.append((now.nanoseconds * 1e-9, r.x, r.y, r.theta))
        do_scan = self.step_count % self.scan_every == 0
        if do_scan or self.step_count % self.odom_every == 0:
            self.publish_odom(stamp)
        if do_scan:
            # The scan ends at this stamp (the sweep started lidar_sweep_time earlier),
            # so the odom TF published just above is what slam_node looks up for its end.
            self.publish_scan(now)
            self.publish_truth(stamp)
            if self.boxes:
                self.publish_camera(stamp)

    # --------------------------------------------------------------- outputs
    def publish_static_tf(self):
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for parent, child, z, yaw in (('base_footprint', 'base_link', BASE_LINK_Z, 0.0),
                                      ('base_link', 'lidar_link', LIDAR_Z, LIDAR_YAW)):
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.z = z
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = yaw_to_quat(yaw)
            tfs.append(t)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'camera'
        t.transform.translation.x = fake_camera.CAM_X
        t.transform.translation.z = fake_camera.CAM_Z
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = fake_camera.CAM_QUAT
        tfs.append(t)
        self.static_tf_pub.sendTransform(tfs)

    def fork_hides(self, corners):
        return False      # no fork here: physics_mbot.py

    def publish_camera(self, stamp):
        """What apriltag_ros publishes: a /detections entry and TF camera -> tag for each tag read."""
        Detection, DetectionArray = self.det_types
        msg = DetectionArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera'
        tfs = []
        r = self.robot
        for tag_id, (x, y, z), q, corners in fake_camera.visible_tags(
                self.boxes, self.world, *fake_camera.camera_pose(r.x, r.y, r.theta), self.rng):
            if self.fork_hides(corners):
                continue
            det = Detection()
            det.family = 'tagCustom48h12'
            det.id = tag_id
            det.decision_margin = 100.0
            det.centre.x = sum(c[0] for c in corners) / 4
            det.centre.y = sum(c[1] for c in corners) / 4
            for k, (u, v) in enumerate(corners):
                det.corners[k].x, det.corners[k].y = u, v
            msg.detections.append(det)
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'camera'
            t.child_frame_id = f'tagCustom48h12:{tag_id}'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            tfs.append(t)
        self.det_pub.publish(msg)
        if tfs:
            self.tf_pub.sendTransform(tfs)
        self.publish_box_markers(stamp, {d.id for d in msg.detections})

    def to_start_frame(self, x, y, yaw):
        """World pose -> the start pose's frame (= SLAM's map frame)."""
        sx, sy, sth = self.start
        c, s = math.cos(-sth), math.sin(-sth)
        return c * (x - sx) - s * (y - sy), s * (x - sx) + c * (y - sy), yaw - sth

    def publish_box_markers(self, stamp, seen):
        """RViz: each box, its tag faces (green while read) and IDs, and the camera's view."""
        def marker(ns, mid, mtype, frame='map'):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, frame
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            return m

        def place(m, x, y, z, yaw):
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            (m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z, m.pose.orientation.w) = yaw_to_quat(yaw)

        arr = MarkerArray()
        half = fake_camera.BOX_SIZE / 2
        for k, b in enumerate(self.boxes):
            m = marker('box', k, Marker.CUBE)
            place(m, *self.to_start_frame(b.x, b.y, b.yaw)[:2], b.z + 0.059, self.to_start_frame(0, 0, b.yaw)[2])
            m.scale.x = m.scale.y = fake_camera.BOX_SIZE
            m.scale.z = 0.118
            m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.4, 0.2, 0.9
            arr.markers.append(m)
            for side, (tag_id, face) in enumerate(b.tags):
                a = b.yaw + face
                fx, fy, fyaw = self.to_start_frame(b.x + (half + 0.002) * math.cos(a),
                                                   b.y + (half + 0.002) * math.sin(a), a)
                m = marker('tag', 4 * k + side, Marker.CUBE)
                place(m, fx, fy, b.z + fake_camera.TAG_HEIGHT, fyaw)
                m.scale.x, m.scale.y, m.scale.z = 0.004, 0.09, 0.09
                on = tag_id in seen
                m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 1.0, 0.1, 1.0) if on else (0.9, 0.9, 0.9, 1.0)
                arr.markers.append(m)
                lx, ly, _ = self.to_start_frame(b.x + 0.13 * math.cos(a), b.y + 0.13 * math.sin(a), a)
                m = marker('label', 4 * k + side, Marker.TEXT_VIEW_FACING)
                place(m, lx, ly, b.z + 0.2, 0.0)
                m.text, m.scale.z = str(tag_id), 0.08
                m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                arr.markers.append(m)
        # Camera field of view and range, in base_link
        m = marker('camera', 0, Marker.LINE_STRIP, 'base_link')
        m.header.stamp = Time().to_msg()       # 0: the latest TF. map -> odom lags behind `stamp`
        hf = math.atan2(fake_camera.WIDTH / 2, fake_camera.FX)
        pts = [(fake_camera.CAM_X, 0.0)] + [
            (fake_camera.CAM_X + fake_camera.MAX_RANGE * math.cos(t), fake_camera.MAX_RANGE * math.sin(t))
            for t in np.linspace(-hf, hf, 12)] + [(fake_camera.CAM_X, 0.0)]
        m.points = [Point(x=float(x), y=float(y), z=0.07) for x, y in pts]
        m.scale.x = 0.01
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.85, 0.1, 0.8
        m.pose.orientation.w = 1.0
        arr.markers.append(m)
        self.boxes_pub.publish(arr)

    def publish_odom(self, stamp):
        r = self.robot
        qx, qy, qz, qw = yaw_to_quat(r.oth)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = r.ox_
        t.transform.translation.y = r.oy_
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf_pub.sendTransform(t)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x = r.ox_
        o.pose.pose.position.y = r.oy_
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x = r.odom_v
        o.twist.twist.angular.z = r.odom_w
        self.odom_pub.publish(o)

    def publish_scan(self, end_time):
        r = self.robot
        n = SCAN_RAYS
        period = self.sweep_time if self.lidar_sweep else self.scan_every / self.physics_hz
        if self.lidar_sweep and len(self.pose_hist) >= 2:
            # Like the real sllidar driver: ranges[n-1] is measured first and ranges[0]
            # last (slam_node's kRaysReversedInTime). Cast each ray from the true pose
            # at its own measurement time.
            hist = np.array(self.pose_hist)
            t_end = hist[-1, 0]
            t_ray = t_end - (np.arange(n) / (n - 1)) * period
            xs = np.interp(t_ray, hist[:, 0], hist[:, 1])
            ys = np.interp(t_ray, hist[:, 0], hist[:, 2])
            ths = np.interp(t_ray, hist[:, 0], np.unwrap(hist[:, 3]))
            time_increment = float(np.float32(period / (n - 1)))
        else:
            xs, ys, ths = r.x, r.y, r.theta
            time_increment = 0.0
        # Stamp = time of the first ray. 1 us earlier so slam_node's computed end time
        # (stamp + time_increment * (n - 1)) never lands after the latest odom TF.
        start_time = end_time - rclpy.duration.Duration(
            nanoseconds=int(round((time_increment * (n - 1) + 1e-6) * 1e9)) if time_increment else 0)
        stamp = start_time.to_msg()
        world_angles = ths + LIDAR_YAW + self.scan_angles
        ranges = self.world.cast(xs, ys, world_angles, RANGE_MIN, RANGE_MAX)
        finite = np.isfinite(ranges)
        ranges[finite] += self.rng.normal(0.0, self.range_noise, int(finite.sum()))
        ranges[self.rng.random(len(ranges)) < self.dropout] = np.inf
        ranges[finite & (ranges < RANGE_MIN)] = np.inf

        s = LaserScan()
        s.header.stamp = stamp
        s.header.frame_id = 'lidar_link'
        s.angle_min = float(self.angle_min)
        s.angle_max = float(self.angle_max)
        s.angle_increment = float(self.angle_inc)
        s.time_increment = time_increment
        s.scan_time = float(period)
        s.range_min = RANGE_MIN
        s.range_max = RANGE_MAX
        s.ranges = ranges.astype(np.float32).tolist()
        self.scan_pub.publish(s)

    def true_in_start_frame(self):
        """Ground-truth pose expressed in the frame of the start pose (= SLAM's map frame)."""
        sx, sy, sth = self.start
        dx, dy = self.robot.x - sx, self.robot.y - sy
        c, s = math.cos(-sth), math.sin(-sth)
        return c * dx - s * dy, s * dx + c * dy, wrap(self.robot.theta - sth)

    def true_in_start_frame_str(self):
        x, y, th = self.true_in_start_frame()
        return f'({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg)'

    def publish_truth(self, stamp):
        x, y, th = self.true_in_start_frame()
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = x, y
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = yaw_to_quat(th)
        self.true_pose_pub.publish(ps)

        last = self.true_path.poses[-1].pose.position if self.true_path.poses else None
        if last is None or math.hypot(x - last.x, y - last.y) > 0.02:
            self.true_path.poses.append(ps)
        self.true_path.header.stamp = stamp
        self.true_path_pub.publish(self.true_path)

    def publish_world_map(self):
        w = self.world
        sx, sy, sth = self.start
        c, s = math.cos(-sth), math.sin(-sth)
        dx, dy = w.ox - sx, w.oy - sy

        g = OccupancyGrid()
        g.header.stamp = self.get_clock().now().to_msg()
        g.header.frame_id = 'map'
        g.info.resolution = float(w.res)
        g.info.width, g.info.height = int(w.w), int(w.h)
        g.info.origin.position.x = c * dx - s * dy
        g.info.origin.position.y = s * dx + c * dy
        (g.info.origin.orientation.x, g.info.origin.orientation.y,
         g.info.origin.orientation.z, g.info.origin.orientation.w) = yaw_to_quat(-sth)
        data = np.full(w.occupied.shape, -1, dtype=np.int8)
        data[w.free] = 0
        data[w.occupied] = 100
        g.data = data.ravel().tolist()
        self.world_map_pub.publish(g)


def main():
    rclpy.init()
    try:
        node = FakeMBot()
    except SystemExit as e:
        print(e, file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl+C can invalidate the context while a timer callback is mid-publish.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
