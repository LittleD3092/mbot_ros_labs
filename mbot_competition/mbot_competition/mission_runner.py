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
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from apriltag_msgs.msg import AprilTagDetectionArray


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
        cfg_path = self.get_parameter('config').value
        if not cfg_path or not os.path.isfile(cfg_path):
            raise RuntimeError(f'Config file not found: {cfg_path}')
        with open(cfg_path, 'r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f) or {}
        self.mission = self.cfg.get('mission', {})
        self.map_frame = self.mission.get('map_frame', 'map')
        self.base_frame = self.mission.get('base_frame', 'base_footprint')
        self.odom_topic = self.mission.get('odom_topic', '/odom')
        self.map_topic = self.mission.get('map_topic', '/map')
        self.cmd_vel_topic = self.mission.get('cmd_vel_topic', '/cmd_vel')
        self.tag_topic = self.mission.get('tag_topic', '/detections')
        self.goal_topic = self.mission.get('goal_topic', '/goal_pose')
        self.max_runtime = float(self.mission.get('max_runtime_sec', 600))
        self.goal_timeout = float(self.mission.get('goal_timeout_sec', 90))
        self.stop_distance = float(self.mission.get('stop_distance_m', 0.50))
        self.rotation_speed = float(self.mission.get('rotation_speed_rad_s', 0.35))
        self.rotation_timeout = float(self.mission.get('rotation_timeout_sec', 35))
        self.goal_pub = self.create_publisher(PoseStamped, self.goal_topic, 10)
        # Goal reached: within these of the goal (exploration_node uses 0.15 m too)
        self.goal_tolerance = float(self.mission.get('goal_tolerance_m', 0.15))
        self.yaw_tolerance = float(self.mission.get('goal_yaw_tolerance_rad', 0.2))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.odom = None
        self.odom_received_at = None
        self.map_msg = None
        self.latest_detections = {}
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10)
        self.create_subscription(OccupancyGrid, self.map_topic, self._map_cb, 10)
        self.create_subscription(AprilTagDetectionArray, self.tag_topic, self._tags_cb, 10)
        self.start_pose = None
        self.started_at = time.monotonic()
        self.get_logger().info(f'Mission mode={self.mode}; waiting for TF/Nav2 as needed')

    def _odom_cb(self, msg):
        self.odom = msg
        self.odom_received_at = time.monotonic()

    def _map_cb(self, msg):
        self.map_msg = msg

    def _tags_cb(self, msg):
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

        def arrived():
            p = self._current_pose()
            return (p is not None and
                    math.hypot(p['x'] - x, p['y'] - y) <= self.goal_tolerance and
                    abs(wrap_angle(p['yaw'] - yaw)) <= self.yaw_tolerance)
        return self._spin_wait(arrived, self.goal_timeout, f'goal ({x:.2f}, {y:.2f})')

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
        
    def _stop_robot(self):
        """Publish several zero-velocity commands to ensure the robot stops."""
        stop = Twist()
        for _ in range(3):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)


    def _get_odom_pose(self):
        if self.odom is None:
            return None

        if (self.odom_received_at is None or
                time.monotonic() - self.odom_received_at > 1.0):
            return None

        p = self.odom.pose.pose
        return {
            'x': p.position.x,
            'y': p.position.y,
            'yaw': yaw_from_quaternion(p.orientation)
        }


    def _drive_forward(self, distance):
        """Drive a measured distance using odometry and heading correction."""
        if distance <= 0:
            self.get_logger().error('Forward distance must be positive')
            return False

        if not self._spin_wait(
                lambda: self._get_odom_pose() is not None,
                10, 'fresh odometry'):
            return False

        start = self._get_odom_pose()
        start_x = start['x']
        start_y = start['y']
        target_yaw = start['yaw']

        speed_limit = 0.12
        heading_gain = 1.5
        heading_limit = 0.45
        tolerance = 0.025

        timeout = max(15.0, distance / 0.06 * 2.0 + 10.0)
        deadline = time.monotonic() + timeout

        self.get_logger().info(
            f'Driving forward {distance:.3f} m')

        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

                pose = self._get_odom_pose()
                if pose is None:
                    self.get_logger().error(
                        'Odometry lost or stale during forward movement')
                    return False

                dx = pose['x'] - start_x
                dy = pose['y'] - start_y

                # Distance traveled along the original heading.
                progress = (
                    dx * math.cos(target_yaw) +
                    dy * math.sin(target_yaw)
                )

                remaining = distance - progress

                if remaining <= tolerance:
                    self.get_logger().info(
                        f'Forward movement complete: {progress:.3f} m')
                    return True

                heading_error = wrap_angle(target_yaw - pose['yaw'])

                # Reduce speed near the target to limit overshoot.
                linear_speed = min(speed_limit, max(0.035, remaining * 0.7))

                cmd = Twist()
                cmd.linear.x = linear_speed
                cmd.angular.z = max(
                    -heading_limit,
                    min(heading_limit, heading_gain * heading_error)
                )

                self.cmd_pub.publish(cmd)

            self.get_logger().error(
                f'Forward movement timed out after {distance:.3f} m')
            return False

        finally:
            self._stop_robot()


    def _turn_relative(self, direction, angle_degrees):
        """Turn a measured angle using accumulated odometry yaw."""
        if direction not in ('left', 'right'):
            self.get_logger().error(
                f'Invalid turn direction: {direction}')
            return False

        if angle_degrees <= 0:
            self.get_logger().error('Turn angle must be positive')
            return False

        if not self._spin_wait(
                lambda: self._get_odom_pose() is not None,
                10, 'fresh odometry'):
            return False

        start = self._get_odom_pose()
        previous_yaw = start['yaw']

        direction_sign = 1.0 if direction == 'left' else -1.0
        target_angle = math.radians(angle_degrees)
        accumulated = 0.0

        tolerance = math.radians(2.0)
        base_speed = min(abs(self.rotation_speed), 0.35)

        timeout = max(
            10.0,
            angle_degrees / max(math.degrees(base_speed), 1.0) * 2.0 + 5.0
        )
        deadline = time.monotonic() + timeout

        self.get_logger().info(
            f'Turning {direction} {angle_degrees:.1f} degrees')

        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

                pose = self._get_odom_pose()
                if pose is None:
                    self.get_logger().error(
                        'Odometry lost or stale during turning')
                    return False

                current_yaw = pose['yaw']
                yaw_change = wrap_angle(current_yaw - previous_yaw)

                accumulated += direction_sign * yaw_change
                previous_yaw = current_yaw

                remaining = target_angle - accumulated

                if remaining <= tolerance:
                    self.get_logger().info(
                        f'Turn complete: {math.degrees(accumulated):.1f} degrees')
                    return True

                # Slow down as the target angle approaches.
                angular_speed = min(
                    base_speed,
                    max(0.08, remaining * 1.2)
                )

                cmd = Twist()
                cmd.angular.z = direction_sign * angular_speed
                self.cmd_pub.publish(cmd)

            self.get_logger().error(
                f'Turn timed out: completed {math.degrees(accumulated):.1f} '
                f'of {angle_degrees:.1f} degrees')
            return False

        finally:
            self._stop_robot()


    def _run_relative_route(self, movements):
        """Execute a sequence of relative forward and turn instructions."""
        if not movements:
            self.get_logger().error('Event 1 relative route is empty')
            return False

        if not self._capture_start():
            return False

        if not self._spin_wait(
                lambda: self._get_odom_pose() is not None,
                10, 'fresh odometry'):
            return False

        for index, movement in enumerate(movements, 1):
            movement_type = movement.get('type')

            self.get_logger().info(
                f'Event 1 movement {index}/{len(movements)}: '
                f'{movement_type}')

            if movement_type == 'forward':
                distance = float(movement.get('distance', 0.0))
                success = self._drive_forward(distance)

            elif movement_type == 'turn':
                direction = str(movement.get('direction', '')).lower()
                angle = float(movement.get('angle', 0.0))
                success = self._turn_relative(direction, angle)

            else:
                self.get_logger().error(
                    f'Unknown Event 1 movement type: {movement_type}')
                return False

            if not success:
                self.get_logger().error(
                    f'Event 1 stopped at movement {index}')
                return False

        self.get_logger().info('Prescribed Event 1 route completed')

        # Preserve the original mission behavior: return to the captured
        # starting map pose after completing the prescribed route.
        ok = self._return_to_start()
        self._log_pose_error()
        return ok

    def _run_route(self):
        event1 = self.cfg.get('event1', {})

        # New relative movement route.
        route = event1.get('route', {})
        movements = route.get('movements', [])

        if movements:
            return self._run_relative_route(movements)

        # Backward compatibility with the original absolute Nav2 waypoints.
        waypoints = event1.get('waypoints', [])

        if not waypoints:
            self.get_logger().error(
                'No Event 1 route configured. Add event1.route.movements '
                'or event1.waypoints to competition.yaml.')
            return False

        if not self._capture_start():
            return False

        for i, wp in enumerate(waypoints, 1):
            self.get_logger().info(
                f'Event 1 waypoint {i}/{len(waypoints)}')

            if not self._send_goal(
                    wp['x'], wp['y'], wp.get('yaw', 0.0)):
                return False

        ok = self._return_to_start()
        self._log_pose_error()
        return ok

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

    def _rotate_360(self):
        # Four 90-degree heading goals on the spot: controller_node publishes /cmd_vel all the
        # time, so publishing it from here would fight it.
        pose = self._current_pose()
        if pose is None:
            return False
        self.get_logger().info('Performing 360-degree inspection rotation')
        return all(self._send_goal(pose['x'], pose['y'], wrap_angle(pose['yaw'] + k * math.pi / 2))
                   for k in (1, 2, 3, 4))

    def _patrol(self):
        tags = self._load_tag_positions()
        required = int(self.cfg.get('event2', {}).get('required_patrol_tag_count', 4))
        ids = sorted(tags.keys())[:required]
        if len(ids) < required:
            self.get_logger().error(
                f'Need {required} surveyed tag positions; only found {len(ids)}')
            return False
        if not self._capture_start():
            return False
        for tag_id in ids:
            tag = tags[tag_id]
            self.get_logger().info(f'Patrolling AprilTag {tag_id}')
            # Tag pose is the tag center; approach to configured 0.50m stand-off.
            # The stored yaw points from robot approach toward tag.
            yaw = float(tag.get('yaw', 0.0))
            x = float(tag['x']) - self.stop_distance * math.cos(yaw)
            y = float(tag['y']) - self.stop_distance * math.sin(yaw)
            if not self._send_goal(x, y, yaw):
                return False
            if not self._rotate_360():
                self.get_logger().error(f'Inspection rotation failed at tag {tag_id}')
                return False
        ok = self._return_to_start()
        self._log_pose_error()
        return ok

    def _recover_localization(self):
        # localization_node runs with global_init (event2.launch.py): it finds the start pose
        # by matching the lidar scan against the map, then publishes map->base. Keep still until then.
        self._load_tag_positions()  # fail now, not after localizing, if the patrol has no tags
        self.get_logger().info('Waiting for localization_node to find the start pose (lidar search)')
        if not self._spin_wait(lambda: self._current_pose() is not None, self.max_runtime,
                               'map->base transform from the lidar search'):
            return False
        return self._patrol()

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
