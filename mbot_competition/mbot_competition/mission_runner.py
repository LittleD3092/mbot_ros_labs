#!/usr/bin/env python3
"""Competition mission coordinator for this workspace's mbot_nav stack.

Goals go to mbot_nav's navigation_node on /goal_pose (it is not Nav2: no action, no result).
Event 1 route coordinates and Event 2 tag map must be configured first.
"""
import math
import os
import time
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from mbot_interfaces.msg import Pose2DArray
from geometry_msgs.msg import Pose2D
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from apriltag_msgs.msg import AprilTagDetectionArray


TAG_FRAME_PREFIX = 'tagCustom48h12:'   # apriltag_ros: camera -> tagCustom48h12:<id> (as in tag_mapper)


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                      1.0 - 2.0 * (q.y*q.y + q.z*q.z))


def quaternion_from_yaw(yaw):
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class CompetitionMission(Node):
    def __init__(self):
        super().__init__('mbot_competition_mission')
        self.declare_parameter('mode', 'event1_accuracy')
        self.declare_parameter('config', '')
        self.declare_parameter('tag_positions_file', '')
        self.mode = self.get_parameter('mode').value
        self.tags_on_walls = self.declare_parameter('tags_on_walls', False).value   # as in tag_mapper
        cfg_path = self.get_parameter('config').value
        if not cfg_path or not os.path.isfile(cfg_path):
            raise RuntimeError(f'Config file not found: {cfg_path}')
        with open(cfg_path, 'r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f) or {}
        self.mission = self.cfg.get('mission', {})
        self.map_frame = self.mission.get('map_frame', 'map')
        self.base_frame = self.mission.get('base_frame', 'base_footprint')
        self.map_topic = self.mission.get('map_topic', '/map')
        self.cmd_vel_topic = self.mission.get('cmd_vel_topic', '/cmd_vel')
        self.tag_topic = self.mission.get('tag_topic', '/detections')
        self.goal_topic = self.mission.get('goal_topic', '/goal_pose')
        self.max_runtime = float(self.mission.get('max_runtime_sec', 600))
        self.goal_timeout = float(self.mission.get('goal_timeout_sec', 90))
        self.stop_distance = float(self.mission.get('stop_distance_m', 0.50))
        self.goal_pub = self.create_publisher(PoseStamped, self.goal_topic, 10)
        # Goal reached: within these of the goal (exploration_node uses 0.15 m too)
        self.goal_tolerance = float(self.mission.get('goal_tolerance_m', 0.15))
        # controller_node turns to within 0.05 rad. 0.2 here ended every goal ~11 deg short, so the
        # 360 at a tag started off target
        self.yaw_tolerance = float(self.mission.get('goal_yaw_tolerance_rad', 0.1))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.map_msg = None
        self.latest_detections = {}
        self.camera_frame = 'camera'   # from /detections headers once they arrive
        # Event 1 route straight to controller_node (latched there, like navigation_node's)
        self.waypoints_pub = self.create_publisher(
            Pose2DArray, '/waypoints', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, self.map_topic, self._map_cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(AprilTagDetectionArray, self.tag_topic, self._tags_cb, 10)
        self.start_pose = None
        self.started_at = time.monotonic()
        self.get_logger().info(f'Mission mode={self.mode}; waiting for TF/Nav2 as needed')

    def _map_cb(self, msg):
        self.map_msg = msg

    def _tags_cb(self, msg):
        self.camera_frame = msg.header.frame_id or self.camera_frame
        for detection in msg.detections:
            try:
                tag_id = int(detection.id)
                self.latest_detections[tag_id] = detection
            except Exception:
                continue

    def _spin_wait(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        self.get_logger().error(f'Timeout waiting for {description}')
        return False

    def _current_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            return {'x': t.x, 'y': t.y, 'yaw': yaw_from_quaternion(q)}
        except TransformException:
            return None

    def _capture_start(self):
        if not self._spin_wait(lambda: self._current_pose() is not None, 30,
                               f'TF {self.map_frame}->{self.base_frame}'):
            return False
        self.start_pose = self._current_pose()
        self.get_logger().info(
            f'Start pose captured: x={self.start_pose["x"]:.3f}, '
            f'y={self.start_pose["y"]:.3f}, yaw={self.start_pose["yaw"]:.3f}')
        return True

    def _send_goal(self, x, y, yaw):
        # navigation_node plans and controller_node drives; there is no result message,
        # so wait until the robot is at the goal (position and heading) or time out.
        if not self._spin_wait(lambda: self.goal_pub.get_subscription_count() > 0, 10,
                               f'navigation_node on {self.goal_topic}'):
            return False
        goal = PoseStamped()
        goal.header.frame_id = self.map_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation = quaternion_from_yaw(float(yaw))
        self.goal_pub.publish(goal)

        # Give up early if the robot stops moving (no path: navigation_node only logs it)
        STALL_SEC = 10.0
        last = {'p': None, 't': time.monotonic()}

        def arrived():
            p = self._current_pose()
            if p is None:
                return False
            q = last['p']
            if q is None or math.hypot(p['x'] - q['x'], p['y'] - q['y']) > 0.02 or \
                    abs(wrap_angle(p['yaw'] - q['yaw'])) > 0.05:
                last['p'], last['t'] = p, time.monotonic()
            return (math.hypot(p['x'] - x, p['y'] - y) <= self.goal_tolerance and
                    abs(wrap_angle(p['yaw'] - yaw)) <= self.yaw_tolerance)

        def done():
            return arrived() or time.monotonic() - last['t'] > STALL_SEC
        if self._spin_wait(done, self.goal_timeout, f'goal ({x:.2f}, {y:.2f})') and arrived():
            return True
        self.get_logger().warn(f'Goal ({x:.2f}, {y:.2f}) not reached (no progress for {STALL_SEC:.0f} s or timeout)')
        return False

    def _return_to_start(self):
        if not self.start_pose:
            return False
        self.get_logger().info('Returning to captured starting pose')
        return self._send_goal(self.start_pose['x'], self.start_pose['y'],
                               self.start_pose['yaw'])

    def _pose_error(self):
        current = self._current_pose()
        if not current or not self.start_pose:
            return None
        return (abs(current['x'] - self.start_pose['x']),
                abs(current['y'] - self.start_pose['y']),
                abs(math.degrees(wrap_angle(current['yaw'] -
                                            self.start_pose['yaw']))))
        
    def _run_route(self):
        """Event 1: drive the prescribed route on the SLAM map and stop at the start pose.

        The moves in event1.route.movements become corner points from the start pose, so an error
        in one leg doesn't carry into the next. controller_node follows them (pure pursuit on the
        map->base pose from slam_node); the last point is the start pose with the start heading.
        """
        movements = self.cfg.get('event1', {}).get('route', {}).get('movements', [])
        if not movements:
            self.get_logger().error('No Event 1 route: add event1.route.movements to competition.yaml')
            return False
        if not self._capture_start():
            return False
        x, y, yaw = self.start_pose['x'], self.start_pose['y'], self.start_pose['yaw']
        corners = []
        for m in movements:
            if m.get('type') == 'forward':
                x += float(m['distance']) * math.cos(yaw)
                y += float(m['distance']) * math.sin(yaw)
                corners.append(Pose2D(x=x, y=y, theta=yaw))
            elif m.get('type') == 'turn' and m.get('direction') in ('left', 'right'):
                sign = 1.0 if m['direction'] == 'left' else -1.0
                yaw = wrap_angle(yaw + sign * math.radians(float(m['angle'])))
            else:
                self.get_logger().error(f'Bad Event 1 movement: {m}')
                return False
        if not corners:
            self.get_logger().error('Event 1 route has no forward moves')
            return False
        corners[-1].theta = yaw  # the final heading, after the last turn
        if not self._spin_wait(lambda: self.waypoints_pub.get_subscription_count() > 0, 10,
                               'controller_node on /waypoints'):
            return False
        self.waypoints_pub.publish(Pose2DArray(poses=corners))
        end = corners[-1]
        self.get_logger().info(f'Event 1 route sent: {len(corners)} corners, ending at '
                               f'({end.x:.2f}, {end.y:.2f}, {math.degrees(end.theta):.0f} deg)')

        def arrived():
            p = self._current_pose()
            return (p is not None and math.hypot(p['x'] - end.x, p['y'] - end.y) <= self.goal_tolerance
                    and abs(wrap_angle(p['yaw'] - end.theta)) <= self.yaw_tolerance)
        # The route ends where it starts: count arrival only after the robot has left
        if not self._spin_wait(lambda: not arrived(), 10, 'the robot leaving the start'):
            return False
        moving_since = time.monotonic()  # ~ when the robot starts moving (15 cm out): how the speed run is timed
        if not self._spin_wait(arrived, self.max_runtime, 'the end of the route'):
            return False
        arrived_at = time.monotonic()
        # shortcut: arrived() is looser than the controller's own stop (1.5 cm, 0.05 rad), so give
        # it a moment to finish; listen for the controller being idle if this proves too short.
        end_wait = time.monotonic() + 3.0
        while time.monotonic() < end_wait:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info(f'Event 1 route done: {arrived_at - moving_since:.1f} s after it left the start '
                               f'({arrived_at - self.started_at:.1f} s after the mission started)')
        self._log_pose_error()
        return True

    def _log_pose_error(self):
        err = self._pose_error()
        if err:
            self.get_logger().info(
                f'Final pose error: dx={err[0]:.3f}m, dy={err[1]:.3f}m, '
                f'dtheta={err[2]:.1f}deg')
        else:
            self.get_logger().warn('Could not calculate final pose error')

    def _load_tag_positions(self):
        event2 = self.cfg.get('event2', {})
        path = self.get_parameter('tag_positions_file').value
        if not path:
            path = event2.get('tag_positions_file', 'tag_positions.yaml')
            if not os.path.isabs(path):
                path = os.path.join(os.path.dirname(self.get_parameter('config').value), path)
        if not os.path.isfile(path):
            raise RuntimeError(f'Tag positions file missing: {path}. Run tag_mapper first.')
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        tags = data.get('tags', [])
        return {int(t['id']): t for t in tags}

    def _approach(self, tag):
        """Where to stand for a tag, facing the tag's face centre: on an arc in front of a face
        with that ID (the one Level 1 saw or the opposite one: 1/2/1/2), up to MAX_OFF from
        straight on, the spot nearest the robot that has room. The rule needs the tag in view
        within 0.5 m, not straight on; head-on only, the robot drove around the box when it came
        from the side (boxes stand near walls, so the other face rarely has room).
        Returns the spots with room, nearest first; straight on to the seen face if none has."""
        MAX_OFF = math.radians(45)   # AprilTags read reliably this far off straight on
        BOX_HALF = 0.05
        seen = float(tag.get('yaw', 0.0))   # robot -> tag, straight on to the face Level 1 saw
        options = []
        # tags_on_walls: the back of a paper is the other side of the wall
        for face in (seen,) if self.tags_on_walls else (seen, wrap_angle(seen + math.pi)):
            fx = float(tag['x']) - BOX_HALF * math.cos(face)   # face centre
            fy = float(tag['y']) - BOX_HALF * math.sin(face)
            for k in range(-3, 4):
                yaw = wrap_angle(face + k * MAX_OFF / 3)
                x = fx - (self.stop_distance - BOX_HALF) * math.cos(yaw)
                y = fy - (self.stop_distance - BOX_HALF) * math.sin(yaw)
                if self._room_at(x, y) and self._clear_view(x, y, fx, fy):
                    options.append((x, y, yaw))
        if not options:   # no map, or no room anywhere: straight on, and hope
            options = [(float(tag['x']) - self.stop_distance * math.cos(seen),
                        float(tag['y']) - self.stop_distance * math.sin(seen), seen)]
        p = self._current_pose()
        if p is not None:
            options.sort(key=lambda o: math.hypot(o[0] - p['x'], o[1] - p['y']))
        return options

    def _clear_view(self, x, y, fx, fy):
        """Nothing but known free cells on the line from the robot at (x, y) to the tag at (fx, fy)
        (a wall corner in between hides the tag), up to the box's own cells."""
        m = self.map_msg
        if m is None:
            return False
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        d = math.hypot(fx - x, fy - y)
        n = int((d - 0.04) / (res / 2))   # stop short of the box (tag_mapper grows it a cell)
        for i in range(n + 1):
            t = i * (res / 2) / d
            gx, gy = int((x + t * (fx - x) - ox) / res), int((y + t * (fy - y) - oy) / res)
            if not (0 <= gx < m.info.width and 0 <= gy < m.info.height):
                return False
            v = m.data[gy * m.info.width + gx]
            if v < 0 or v >= 50:
                return False
        return True

    def _room_at(self, x, y, radius=0.15):
        """No wall, box or unknown cell within radius (robot 0.10 + the planner's clearance)."""
        m = self.map_msg
        if m is None:
            return False
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        k = int(math.ceil(radius / res))
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        for gy in range(cy - k, cy + k + 1):
            for gx in range(cx - k, cx + k + 1):
                if math.hypot(ox + (gx + 0.5) * res - x, oy + (gy + 0.5) * res - y) > radius:
                    continue
                if not (0 <= gx < m.info.width and 0 <= gy < m.info.height):
                    return False
                v = m.data[gy * m.info.width + gx]
                if v < 0 or v >= 50:
                    return False
        return True

    def _pause(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _tag_distance(self, tag_id):
        """(distance, sideways) camera to tag in m if the camera reads it now (a sighting under
        1 s old), else None. sideways: optical frame x, + = the tag is right of the image centre."""
        self._pause(0.5)   # stop: a visible signal, and a frame or two at rest
        try:
            tf = self.tf_buffer.lookup_transform(self.camera_frame, f'{TAG_FRAME_PREFIX}{tag_id}',
                                                 rclpy.time.Time())
        except TransformException:
            return None
        if (self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds > 1e9:
            return None
        t = tf.transform.translation
        return math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z), t.x

    def _rotate_360(self, yaw):
        """Once around, from and back to `yaw` (facing the tag)."""
        # Four 90-degree heading goals on the spot: controller_node publishes /cmd_vel all the
        # time, so publishing it from here would fight it.
        pose = self._current_pose()
        if pose is None:
            return False
        self.get_logger().info('Performing 360-degree inspection rotation')
        return all(self._send_goal(pose['x'], pose['y'], wrap_angle(yaw + k * math.pi / 2))
                   for k in (1, 2, 3, 4))

    def _set_start_pose(self):
        """Level 2 starts where Level 1 did: the saved map's origin (SLAM started there). Tell
        localization_node, instead of '2D Pose Estimate' in RViz; repeat until it localizes."""
        pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame   # stamp 0: latest odometry
        msg.pose.pose.orientation.w = 1.0
        start, sent = time.monotonic(), 0.0   # spin_once returns early when messages come in: count seconds
        while rclpy.ok() and time.monotonic() - start < 30:
            if self._current_pose() is not None:
                return True
            if time.monotonic() - sent > 1.0:
                pub.publish(msg)
                sent = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().error('localization_node did not take the start pose')
        return False

    def _patrol(self):
        tags = self._load_tag_positions()
        required = int(self.cfg.get('event2', {}).get('required_patrol_tag_count', 4))
        # One visit per box, in ascending ID order: each box has two IDs on alternate faces
        # (1/2, 3/4, ...), and tag_mapper lists every ID it saw at the box's position, so the
        # four lowest IDs (1, 2, 3, 4) were only two boxes. Visit the lowest ID seen on each box.
        lowest = {}
        for tag_id in sorted(tags):
            lowest.setdefault((round(float(tags[tag_id]['x']), 3), round(float(tags[tag_id]['y']), 3)), tag_id)
        # tags_on_walls: every ID counts on its own, whatever it is on. All of them, not only four.
        ids = sorted(tags) if self.tags_on_walls else sorted(lowest.values())[:required]
        if not ids:
            self.get_logger().error('No surveyed tag boxes')
            return False
        if len(ids) < required:   # each tag scores on its own: patrol the ones Level 1 found
            self.get_logger().warn(
                f'Only {len(ids)} of {required} tag boxes surveyed: patrolling those')
        if self.mode == 'event2_patrol' and not self._set_start_pose():
            return False
        if not self._capture_start():
            return False
        # Stops are picked on the map (room, line of sight): without it every tag is straight on
        self._spin_wait(lambda: self.map_msg is not None, 10, f'the map on {self.map_topic}')
        all_reached = True
        for tag_id in ids:
            tag = tags[tag_id]
            self.get_logger().info(f'Patrolling AprilTag {tag_id}')
            # Spots to see the tag from, nearest first; next one if the robot can't get there
            # (no path: it stops moving). A tag that can't be reached is skipped, not the patrol.
            reached = False
            spots = self._approach(tag)
            for x, y, yaw in spots[:3]:
                self.get_logger().info(
                    f'Approaching at ({x:.2f}, {y:.2f}), {math.degrees(abs(wrap_angle(yaw - float(tag.get("yaw", 0.0))))):.0f} '
                    f'deg from straight on to the face Level 1 saw')
                if self._send_goal(x, y, yaw):
                    reached = True
                    break
            if not reached:
                self.get_logger().error(f'Could not reach tag {tag_id}: skipping it')
                all_reached = False
                continue
            seen = self._tag_distance(tag_id)
            if seen is None:   # e.g. too slanted: from the spot nearest to straight on
                spot = min(spots, key=lambda s: abs(wrap_angle(s[2] - float(tag.get('yaw', 0.0)))))
                if spot != (x, y, yaw):
                    self.get_logger().info(f'Tag {tag_id} not in view: trying from ({spot[0]:.2f}, {spot[1]:.2f})')
                    if self._send_goal(*spot):
                        yaw = spot[2]
                        seen = self._tag_distance(tag_id)
            if seen is None:
                self.get_logger().warn(f'At tag {tag_id}: NOT in the camera view')
            else:
                d, side = seen
                self.get_logger().info(
                    f'At tag {tag_id}: in view, {d:.2f} m from the camera (rule: 0.50), '
                    f'{abs(side) * 100:.0f} cm {"right" if side > 0 else "left"} of the image centre')
            if not self._rotate_360(yaw):
                self.get_logger().error(f'Inspection rotation failed at tag {tag_id}')
                all_reached = False
            self._pause(0.5)   # a short stop after the turn too
            self.get_logger().info(f'Tag {tag_id} done')
        ok = self._return_to_start()
        self._log_pose_error()
        return ok and all_reached and len(ids) >= required

    def _recover_localization(self):
        # localization_node runs with global_init (event2.launch.py): it finds the start pose
        # by matching the lidar scan against the map, then publishes map->base. Keep still until then.
        # Where the scan fits several places equally (a symmetric room, sim Event 2 world), it
        # waits and lists them on /global_candidates: a surveyed tag in view picks one.
        tags = self._load_tag_positions()  # fail now, not after localizing, if the patrol has no tags
        self.candidates, self.candidates_at, self.scan = [], 0.0, None
        self.tag_seen = False
        self.create_subscription(PoseArray, '/global_candidates', self._candidates_cb, 10)
        init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.get_logger().info('Waiting for localization_node to find the start pose (lidar search)')
        # No tag in view: look around. Turn LOOK_TURN in place, stop, look; repeat. Safe without
        # a pose (no translation), and controller_node publishes nothing until localized.
        # A full circle without any tag (all over ~1 m away): drive LOOK_DRIVE where the lidar is
        # clear, then look again. The lidar can't see the boxes, but a near one would have shown a tag.
        LOOK_TURN, LOOK_SPEED, LOOK_WAIT = math.radians(45), 0.8, 2.5
        LOOK_DRIVE, DRIVE_SPEED = 0.30, 0.15
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(AprilTagDetectionArray, self.tag_topic, self._any_tag_cb, 10)
        turns, drive_until = 0, 0.0   # turns since the last drive or tag
        placed = self._odom_yaw()   # to face the way it was placed again after looking around
        start = time.monotonic()
        deadline, sent, turn_until, still_since = start + self.max_runtime, 0.0, 0.0, start
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if placed is None and not turn_until:
                placed = self._odom_yaw()   # TF may not be in yet at the start
            if self._current_pose() is not None:
                self.cmd_pub.publish(Twist())
                turned = self._odom_yaw()
                if placed is not None and turned is not None and abs(wrap_angle(turned - placed)) > 0.05:
                    p = self._current_pose()
                    self._send_goal(p['x'], p['y'], wrap_angle(p['yaw'] - (turned - placed)))
                return self._patrol()
            now = time.monotonic()
            if self.tag_seen:
                turns, self.tag_seen = 0, False
            if now < drive_until:
                ahead = Twist()
                if self._clear_ahead(0.05):
                    ahead.linear.x = DRIVE_SPEED
                self.cmd_pub.publish(ahead)
                continue
            if now < turn_until:
                turn = Twist()
                turn.angular.z = LOOK_SPEED
                self.cmd_pub.publish(turn)
                continue
            if turn_until and now - turn_until < 0.3:
                self.cmd_pub.publish(Twist())   # stop before looking
                still_since = now
                continue
            # Candidates from a scan taken since the robot stopped, and not right after a pick
            fresh = self.candidates_at > still_since + 0.3 and now - sent > 3.0
            pose = self._pick_by_tag(tags) if fresh else None
            if pose is not None:
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = self.map_frame   # stamp 0: latest odometry (robot is still)
                msg.pose.pose = pose
                init_pub.publish(msg)
                sent = now
                self.get_logger().info(
                    f'Lidar fits {len(self.candidates)} places; the tag in view picks '
                    f'({pose.position.x:.2f}, {pose.position.y:.2f}, '
                    f'{math.degrees(yaw_from_quaternion(pose.orientation)):.0f} deg)')
            elif fresh and len(self.candidates) >= 2 and now - still_since > LOOK_WAIT:
                self.get_logger().info('Lidar fits several places and no surveyed tag in view: turning to look',
                                       throttle_duration_sec=10.0)
                if turns >= 8 and self._clear_ahead(LOOK_DRIVE):
                    self.get_logger().info(f'No tag all around: driving {LOOK_DRIVE:.1f} m to look from there')
                    turns, drive_until = 0, now + LOOK_DRIVE / DRIVE_SPEED
                    turn_until = drive_until   # then stop and look, as after a turn
                else:
                    turns += 1
                    turn_until = now + LOOK_TURN / LOOK_SPEED
        self.cmd_pub.publish(Twist())
        self.get_logger().error('Timeout waiting for the map->base transform from the lidar search')
        return False

    def _odom_yaw(self):
        try:
            tf = self.tf_buffer.lookup_transform('odom', self.base_frame, rclpy.time.Time())
            return yaw_from_quaternion(tf.transform.rotation)
        except TransformException:
            return None

    def _scan_cb(self, msg):
        self.scan = msg

    def _any_tag_cb(self, msg):
        self.tag_seen = self.tag_seen or bool(msg.detections)

    def _clear_ahead(self, dist):
        """No wall in the robot's way for dist m (0.10 m robot radius + 0.05 m), by a fresh scan."""
        scan = self.scan
        if scan is None or (self.get_clock().now() - rclpy.time.Time.from_msg(scan.header.stamp)).nanoseconds > 1e9:
            return False
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, scan.header.frame_id, rclpy.time.Time()).transform
        except TransformException:
            return False
        yaw = yaw_from_quaternion(tf.rotation)
        for i, d in enumerate(scan.ranges):
            if not scan.range_min < d < scan.range_max:
                continue
            a = yaw + scan.angle_min + i * scan.angle_increment
            x, y = tf.translation.x + d * math.cos(a), tf.translation.y + d * math.sin(a)
            if abs(y) < 0.15 and 0.0 < x < dist + 0.15:
                return False
        return True

    def _candidates_cb(self, msg):
        # When their scan was taken, not when they arrived: a search takes over 1 s on the robot
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        self.candidates, self.candidates_at = list(msg.poses), time.monotonic() - age

    def _pick_by_tag(self, tags):
        """Of the tied candidates, the one that puts a tag seen now where Level 1 surveyed its
        box (within 0.2 m), if every clearly different candidate puts it over 0.3 m away."""
        if len(self.candidates) < 2:
            return None
        for tag_id, tag in tags.items():
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, f'{TAG_FRAME_PREFIX}{tag_id}',
                                                     rclpy.time.Time())
            except TransformException:
                continue
            if (self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds > 1e9:
                continue   # an old sighting: the tag isn't in view now
            bx, by = tf.transform.translation.x, tf.transform.translation.y

            def err(p):
                yaw = yaw_from_quaternion(p.orientation)
                return math.hypot(p.position.x + math.cos(yaw) * bx - math.sin(yaw) * by - float(tag['x']),
                                  p.position.y + math.sin(yaw) * bx + math.cos(yaw) * by - float(tag['y']))
            # The best lidar fit (localization_node lists them best first) that agrees with the
            # tag; not the smallest tag error: up close a tag barely constrains the heading.
            best = next((p for p in self.candidates if err(p) < 0.2), None)
            if best is None:
                continue
            byaw = yaw_from_quaternion(best.orientation)
            others = [p for p in self.candidates
                      if math.hypot(p.position.x - best.position.x, p.position.y - best.position.y) > 0.3
                      or abs(wrap_angle(yaw_from_quaternion(p.orientation) - byaw)) > math.radians(30)]
            if all(err(p) > 0.3 for p in others):
                return best
        return None

    def _call_trigger(self, service_name, timeout=20.0):
        client = self.create_client(Trigger, service_name)
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f'Forklift service unavailable: {service_name}')
            return False
        future = client.call_async(Trigger.Request())
        if not self._spin_wait(lambda: future.done(), timeout,
                               f'forklift service {service_name}'):
            return False
        response = future.result()
        if response is None or not response.success:
            self.get_logger().error(
                f'Forklift service failed: {getattr(response, "message", "no response")}')
            return False
        self.get_logger().info(response.message)
        return True

    def _warehouse(self):
        pairs = self.cfg.get('event3', {}).get('crate_pairs', [])
        if not pairs:
            self.get_logger().error(
                'event3.crate_pairs is empty. Add surveyed source/target approach poses.')
            return False
        if not self._capture_start():
            return False
        event3 = self.cfg.get('event3', {})
        fork = event3.get('forklift', {})
        lift_service = fork.get('service_name', '/forklift/lift')
        lower_service = fork.get('lower_service_name', '/forklift/lower')
        for pair in pairs:
            label = str(pair.get('pair_id', 'unnamed'))
            source_tag = int(pair.get('source_tag_id', 0))
            target_tag = int(pair.get('target_tag_id', 0))
            if source_tag <= 0 or target_tag <= 0 or source_tag % 2 == 0 or target_tag % 2 == 0:
                self.get_logger().error(
                    f'Crate pair {label}: source_tag_id and target_tag_id must be '
                    'odd forklift-accessible tag IDs.')
                return False
            source = pair.get('source_approach')
            target = pair.get('target_approach')
            if not source or not target:
                self.get_logger().error(
                    f'Crate pair {label}: source_approach and target_approach '
                    'must each define x, y, yaw in map coordinates.')
                return False
            self.get_logger().info(f'Warehouse: moving matching crate pair {label}')
            if not self._send_goal(source['x'], source['y'], source['yaw']):
                return False
            if not self._call_trigger(lift_service):
                return False
            if not self._send_goal(target['x'], target['y'], target['yaw']):
                self.get_logger().error(
                    f'Navigation to target for pair {label} failed; crate may still be lifted. '
                    'Use the lower service only after checking the robot is safe.')
                return False
            if not self._call_trigger(lower_service):
                return False
        self.get_logger().info('Configured warehouse crate-pair sequence completed')
        return True

    def run(self):
        if self.mode in ('event1_accuracy', 'event1_speed'):
            return self._run_route()
        if self.mode == 'event2_patrol':
            return self._patrol()
        if self.mode == 'event2_recovery':
            return self._recover_localization()
        if self.mode == 'event3_warehouse':
            return self._warehouse()
        self.get_logger().error(f'Unknown mode: {self.mode}')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = CompetitionMission()
    try:
        success = node.run()
        node.get_logger().info('MISSION COMPLETE' if success else 'MISSION INCOMPLETE')
    except KeyboardInterrupt:
        node.get_logger().warn('Mission interrupted')
    except Exception as exc:
        node.get_logger().error(f'Mission exception: {exc}')
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
