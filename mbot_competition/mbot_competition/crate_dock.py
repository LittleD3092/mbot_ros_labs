#!/usr/bin/env python3
"""Line up with a crate by its tag, and drive straight up to it (Event 3).

The tag's pose (TF camera -> tagCustom48h12:<id>) is kept in the odom frame, averaged over
sightings, and the robot steers from odometry along the line straight out of the tag's face. So
the camera's delay doesn't matter, and the last stretch works when the tag is out of view. At
`gate` from the face the robot must be lined up, or it backs up and tries again.

Needs only the robot, its odometry and the camera (no map). Try it by itself, with the crate in
view ~0.4 m ahead and nothing else driving:

  ros2 run mbot_competition crate_dock --ros-args -p tag_id:=1 -p stop:=0.18

pick:=true also lifts it: drives the fork in (up to `stop`, 0.09 by default then), calls
/forklift/lift and backs out to `back_to` m from where the crate stood.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from mbot_competition.scan_filter import mount_of, points
from mbot_competition.tag_mapper import quat_to_matrix

ODOM, BASE, TAG_PREFIX = 'odom', 'base_footprint', 'tagCustom48h12:'
SPEED, TURN = 0.08, 0.6          # m/s, rad/s
MAX_STEER = math.radians(20)     # off the line at most: the tag stays in the camera's view (+-29 deg)
# At the gate. The prongs have 2 mm beside them in the pallet's slots, and what has to fit first is their tips:
# 1 deg moves those 3 mm, which can add to the sideways error or cancel it.
TIPS = 0.16                      # m, robot's centre to the prongs' tips (Rack v7_3; 0.185 with v5)
FIT = (0.0015, 0.003, math.radians(1.0))     # off at the tips (m), sideways (m), turned: into the slots
LOOSE = (0.020, 0.015, math.radians(8.0))    # setting a crate down on another: it only has to stay on
BACK_TO = 0.40                   # m from the face: room to line up again (less where a wall is behind)
ALPHA = 0.2                      # weight of a new sighting in the average
JUMP = 0.10                      # m: a sighting this far off is another crate with the same ID
REAR = 0.095 + 0.03              # m: robot's centre to its back, plus the room to keep to a wall there
NEAR = 0.20                      # m: and the first one, from where the crate should be


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def steer(lateral, heading, backwards=False, left=math.inf):
    """(v, w) along the line. lateral: m left of it; heading: rad off it, + = left. left: m to go,
    slower at the end, so that reacting late doesn't push the crate."""
    want = max(-MAX_STEER, min(MAX_STEER, -8.0 * lateral)) * (-1 if backwards else 1)
    err = wrap(want - heading)
    v = min(SPEED, max(0.015, left)) * max(0.0, 1.0 - abs(err) / math.radians(20))   # turn first, then drive
    return (-v if backwards else v), max(-TURN, min(TURN, 3.0 * err))


def room_behind(x, y):
    """How far (m) the robot can back up, from the lidar's beams in the robot's frame."""
    behind = np.sort(-x[(x < -0.10) & (x > -1.0) & (np.abs(y) < 0.10)])
    return behind[2] - REAR if len(behind) > 2 else math.inf     # not one stray beam


class CrateDock:
    def __init__(self, node, tf_buffer, cmd_pub, tag_id, back_to=BACK_TO, near=None):
        self.back_to, self.near = back_to, near   # near: where its face should be (odom x, y), or None
        self.node, self.tf, self.cmd, self.frame = node, tf_buffer, cmd_pub, f'{TAG_PREFIX}{tag_id}'
        self.face = None       # x, y, direction into the face, in odom
        self.last_stamp = node.get_clock().now().nanoseconds   # ignore sightings from before
        self.sightings, self.elsewhere = 0, None    # elsewhere: m, a tag seen too far from `near`
        # Measured, m: how far right of the slots the fork ends up. Measure again after mounting the fork
        if not node.has_parameter('fork_right'):
            node.declare_parameter('fork_right', 0.0)
        self.fork_right = node.get_parameter('fork_right').value
        self.limit = math.inf     # backing up: how far from the face at most
        if not hasattr(node, 'rear_scan'):                        # one subscription for all docks
            node.rear_scan = None
            node.rear_sub = node.create_subscription(LaserScan, '/scan', lambda m: setattr(node, 'rear_scan', m), 10)

    def look(self):
        """Take in a new sighting, if there is one."""
        try:
            t = self.tf.lookup_transform(ODOM, self.frame, rclpy.time.Time())
        except TransformException:
            return
        stamp = rclpy.time.Time.from_msg(t.header.stamp).nanoseconds
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        n = quat_to_matrix(t.transform.rotation)[:, 2]      # tag z: out of the face
        if math.hypot(n[0], n[1]) < 0.5:
            return                                          # not upright: bad pose
        x, y, into = t.transform.translation.x, t.transform.translation.y, math.atan2(-n[1], -n[0])
        if self.face is None:
            off = math.hypot(x - self.near[0], y - self.near[1]) if self.near else 0.0
            if off > NEAR:
                self.elsewhere = off
                return
            self.face = [x, y, into]
        elif math.hypot(x - self.face[0], y - self.face[1]) > JUMP:
            return
        else:
            a = max(ALPHA, 1.0 / (self.sightings + 1))      # plain mean at first
            self.face = [self.face[0] + a * (x - self.face[0]), self.face[1] + a * (y - self.face[1]),
                         self.face[2] + a * wrap(into - self.face[2])]
        self.sightings += 1

    def error(self):
        """(distance to the face, m the fork is left of the line, heading off the line), or None."""
        try:
            t = self.tf.lookup_transform(ODOM, BASE, rclpy.time.Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = t.transform.translation.x - self.face[0], t.transform.translation.y - self.face[1]
        c, s = math.cos(self.face[2]), math.sin(self.face[2])
        return -(c * dx + s * dy), -s * dx + c * dy - self.fork_right, wrap(yaw - self.face[2])

    def may_back(self, dist):
        """False once a wall is close behind. Remembers it: the lidar is blind closer than ~0.15 m."""
        scan, self.node.rear_scan = self.node.rear_scan, None
        mount = scan and mount_of(self.tf, scan.header.frame_id)
        if mount:
            r, x, y = points(scan, mount)
            ok = np.isfinite(r) & (r > 0)
            self.limit = min(self.limit, dist + room_behind(x[ok], y[ok]))
        return dist < self.limit

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    def run(self, stop, gate=0.20, tries=8, timeout=90.0, allowed=FIT):
        """Drive until the robot's centre is `stop` m from the face. True if it got there lined up."""
        log, end = self.node.get_logger(), time.monotonic() + timeout
        seen_by = time.monotonic() + 5.0
        back, passed = False, False
        gate = max(gate, stop)
        tip_ok, lateral_ok, heading_ok = allowed
        try:
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if not passed:            # the fork may nudge the crate: don't chase it
                    self.look()
                if self.sightings < 5:        # stand still until the average is usable
                    self.send()
                    if time.monotonic() > seen_by:
                        log.error(f'{self.frame} not in view' + (
                            f', only one {self.elsewhere:.2f} m from where it should be' if self.elsewhere else ''))
                        return False
                    continue
                e = self.error()
                if e is None:
                    continue
                dist, lateral, heading = e
                if back:
                    if dist < self.back_to and self.may_back(dist):
                        self.send(*steer(lateral, heading, backwards=True))
                        continue
                    back = False
                if not passed and dist <= gate:
                    tip = lateral + TIPS * math.sin(heading)
                    ok = abs(tip) <= tip_ok and abs(lateral) <= lateral_ok and abs(heading) <= heading_ok
                    if not ok and abs(lateral) <= min(tip_ok, lateral_ok):
                        self.send(0.0, math.copysign(max(0.15, min(TURN, 3.0 * abs(heading))), -heading))
                        continue          # on the line, only turned: the fork is still clear of the crate
                    if not ok:
                        tries -= 1
                        log.info(f'Not lined up: {lateral * 1000:.1f} mm, {math.degrees(heading):.1f} deg, tips {tip * 1000:.1f} mm. '
                                 f'{"Backing up" if tries else "Giving up"}')
                        if not tries:
                            return False
                        back, self.limit = True, math.inf
                        continue
                    passed = True
                if dist <= stop:
                    log.info(f'At the crate: {dist * 100:.1f} cm from the face, {lateral * 1000:.1f} mm and '
                             f'{math.degrees(heading):.1f} deg off the line, tips {(lateral + TIPS * math.sin(heading)) * 1000:.1f} mm')
                    return True
                self.send(*steer(lateral, heading, left=dist - stop))
            log.error('Timeout lining up with the crate')
            return False
        finally:
            self.send()

    def face_ahead(self, dist):
        """Take the face as `dist` m straight ahead (a crate on the fork), without seeing it."""
        self.face = [0.0, 0.0, 0.0]
        while self.error() is None:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        x, y, yaw = self.error()                # with the face at the origin: minus x, y, heading
        self.face = [-x + dist * math.cos(yaw), y + dist * math.sin(yaw), yaw]

    def still_there(self):
        """After backing out: the tag still shows where the crate stood, so it isn't on the fork."""
        self.last_stamp, before = self.node.get_clock().now().nanoseconds, self.sightings
        end = time.monotonic() + 1.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            self.look()
        return self.sightings > before + 2

    def back_off(self, dist, timeout=20.0, further=False):
        """Back straight out along the line until `dist` from where the face was, or a wall is close behind.
        further: from where the last one ended, so a wall found then still counts (the lidar may not see it now)."""
        end = time.monotonic() + timeout
        if not further:
            self.limit = math.inf
        try:
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                e = self.error()
                if e is None:
                    continue
                if e[0] >= dist or not self.may_back(e[0]):
                    return True
                self.send(*steer(e[1], e[2], backwards=True))
            return False
        finally:
            self.send()

    def go_in(self, dist, timeout=20.0):
        """Drive along the line again until `dist` from where the face was, the crate on the fork."""
        end = time.monotonic() + timeout
        try:
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                e = self.error()
                if e and e[0] <= dist:
                    return True
                if e:
                    self.send(*steer(e[1], e[2], left=e[0] - dist))
            return False
        finally:
            self.send()

    def turn_to(self, heading, timeout=10.0):
        """Turn on the spot to `heading` off the line into the face."""
        end = time.monotonic() + timeout
        try:
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                e = self.error()
                if e is None:
                    continue
                off = wrap(heading - e[2])
                if abs(off) < 0.01:
                    return True
                self.send(0.0, math.copysign(max(0.15, min(TURN, 3.0 * abs(off))), off))
            return False
        finally:
            self.send()

    def see(self, sightings, timeout=5.0):
        """Stand still and measure the face anew."""
        self.last_stamp, self.sightings = self.node.get_clock().now().nanoseconds, 0
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end and self.sightings < sightings:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            self.look()
        if self.sightings < sightings:
            self.node.get_logger().error(f'{self.frame} not in view')
        return self.sightings >= sightings

    def slip_in(self, stop, turn_at, tries=5):
        """From beside the line, where something stands on it: straight to the point on it `turn_at` m from the face,
        turn there, and in. Not lined up there: out the way it came, and again to the corrected point."""
        self.leg = None
        if not self.see(8):
            return False
        for _ in range(tries):
            e = self.error()
            if e is None:
                return False
            self.leg = CrateDock(self.node, self.tf, self.cmd, 0)
            self.leg.fork_right = 0.0
            x, y, a = self.face
            x += -turn_at * math.cos(a) - self.fork_right * math.sin(a)
            y += -turn_at * math.sin(a) + self.fork_right * math.cos(a)
            self.leg_heading, self.leg_length = math.atan2(-e[1], e[0] - turn_at), math.hypot(e[1], e[0] - turn_at)
            self.leg.face = [x, y, wrap(a + self.leg_heading)]
            if not (self.leg.turn_to(0.0) and self.leg.go_in(0.0) and self.turn_to(0.0) and self.see(8)):
                return False
            if self.run(stop, gate=turn_at + 0.02, tries=1):
                return True
            if not (self.turn_to(self.leg_heading) and self.leg.back_off(self.leg_length)):
                return False
        return False

    def slip_out(self, turn_at, ahead):
        """Back out to the turning point, and the way slip_in came: backwards, or turned around (ahead)."""
        if not self.back_off(turn_at):
            return False
        if not ahead:
            return self.turn_to(self.leg_heading) and self.leg.back_off(self.leg_length)
        x, y, a = self.leg.face
        self.leg.face = [x - self.leg_length * math.cos(a), y - self.leg_length * math.sin(a), wrap(a + math.pi)]
        return self.leg.turn_to(0.0) and self.leg.go_in(0.0)

    def fork(self, service, timeout=15.0):
        client = self.node.create_client(Trigger, service)
        if not client.wait_for_service(timeout_sec=35.0):     # at launch it may still be asking its servo
            self.node.get_logger().error(f'No {service}: is forklift_controller running?')
            return False
        call = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, call, timeout_sec=timeout)
        ok = call.done() and call.result().success
        text = f'{service}: {call.result().message if call.done() else "no answer"}'
        if ok:          # rclpy crashes when one line of code logs at two levels
            self.node.get_logger().info(text)
        else:
            self.node.get_logger().error(text)
        return ok

    def pick(self, stop=0.09, up='/forklift/lift'):
        """Fork down, drive it in, lift, back out."""
        return (self.fork('/forklift/lower') and self.run(stop) and self.fork(up)
                and self.back_off(self.back_to))


def main():
    # rclpy's own Ctrl-C handler would shut ROS down before the wheels could be told to stop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('crate_dock')
    tag = node.declare_parameter('tag_id', 1).value
    pick = node.declare_parameter('pick', False).value
    stop = node.declare_parameter('stop', 0.09 if pick else 0.18).value
    back_to = node.declare_parameter('back_to', BACK_TO).value
    buffer = Buffer()
    TransformListener(buffer, node)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        dock = CrateDock(node, buffer, cmd, tag, back_to)
        ok = dock.pick(stop) if pick else dock.run(stop)
        node.get_logger().info(('' if ok else 'NOT ') + ('PICKED' if pick else 'DOCKED'))
    except KeyboardInterrupt:
        if rclpy.ok():
            cmd.publish(Twist())
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
