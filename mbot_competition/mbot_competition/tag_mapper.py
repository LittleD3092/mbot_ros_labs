#!/usr/bin/env python3
"""Survey AprilTag boxes from the camera, and put them in the planner's map.

The competition's tag boxes (10 cm cube on a 1.8 cm pallet, two IDs on alternate sides:
1/2/1/2) are below the lidar, so SLAM's /map doesn't have them and the planner would drive
into them. For every detection this node takes the tag's pose from TF (apriltag_ros
publishes camera -> tagCustom48h12:<id>; /detections has no pose), puts the box centre half a
box behind the tag face, and groups detections by box position (so all IDs on one box share
one position, whichever side was seen). With tags_on_walls (Event 2's default) tags may also be
papers on the walls, or boxes with one side showing, with any IDs: every ID is its own place,
and a paper is not put in the map as a box. Then:

  /map_nav        the input map plus every box from its first detection, as its real square (for
                  navigation_node and exploration_node: launch them with map_topic:=/map_nav)
  /tag_boxes      visualization_msgs/MarkerArray of the boxes and their IDs, for RViz
  output_file     every few seconds: tags: [{id, x, y, yaw, observations}], x, y = box centre,
                  yaw = the direction the robot looked at that tag from (approach heading)

initial_file (e.g. the Level 1 survey) loads boxes at start, so Levels 2 and 3 avoid them
before the camera sees them again.

  ros2 run mbot_competition tag_mapper --ros-args -p output_file:=$HOME/mbot_ros_labs/mbot_nav/maps/competition_map_e2_tags.yaml
"""
import math
import os

import numpy as np
import rclpy
import yaml
from apriltag_msgs.msg import AprilTagDetectionArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from mbot_competition.wall_checker import dilate

BOX_SIZE = 0.10         # m
SAME_BOX = 0.10         # m: detections whose box centres are closer than this are one box
# m: a tag joins the box holding it or its pair partner (1/2, 3/4, ...: the faces of one box;
# IDs are unique) this close. A few cm of error in each estimate put the other face's box 10-12 cm off and made a
# duplicate box (sim arena 4).
SAME_PAIR = 0.30
MAX_DISTANCE = 0.9      # m: ignore detections further than this (pose gets noisy)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def circular_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


def main_face(headings):
    """Heading of the face seen most often. Each ID is on two opposite faces (1/2/1/2), and the
    mean of both faces' headings points at the other ID's face (sim: the patrol read tag 6
    instead of 5)."""
    def near(h):
        return [a for a in headings if abs(math.atan2(math.sin(a - h), math.cos(a - h))) < math.pi / 4]
    return circular_mean(max((near(h) for h in headings), key=len))


class Box:
    """One tag box: centre and side directions from every detection of any of its tags."""

    def __init__(self):
        self.samples = []       # (x, y, side yaw mod 90 deg as an angle x4)
        self.tags = {}          # id -> [approach headings]

    def add(self, x, y, normal_yaw, tag_id):
        self.samples = (self.samples + [(x, y, 4.0 * normal_yaw)])[-100:]
        self.tags.setdefault(tag_id, [])
        self.tags[tag_id] = (self.tags[tag_id] + [normal_yaw + math.pi])[-100:]

    @property
    def x(self):
        return float(np.median([s[0] for s in self.samples]))

    @property
    def y(self):
        return float(np.median([s[1] for s in self.samples]))

    @property
    def yaw(self):
        """Box heading (its sides are at yaw + k * 90 deg)."""
        return circular_mean([s[2] for s in self.samples]) / 4.0

    def face(self):
        """Centre of the face seen most often, and the heading the robot looked at it with."""
        h = main_face(max(self.tags.values(), key=len))
        return self.x - BOX_SIZE / 2 * math.cos(h), self.y - BOX_SIZE / 2 * math.sin(h), h

    @property
    def observations(self):
        return len(self.samples)


class TagMapper(Node):
    def __init__(self):
        super().__init__('mbot_tag_mapper')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.output_file = os.path.expanduser(p('output_file', '').value)
        self.target_ids = set(int(i) for i in p('target_ids', [1, 2, 3, 4, 5, 6, 7, 8, 9]).value)
        # not 10, 20, ...: the small tags nested inside 1, 2, ... (tags_custom48h12.yaml)
        self.tags_on_walls = p('tags_on_walls', False).value   # any ID (no target_ids), one place each
        self.min_obs = int(p('min_observations', 3).value)
        self.frame_prefix = p('tag_frame_prefix', 'tagCustom48h12:').value
        # m added around everything on /map_nav, for a fork that sticks out of the robot's 0.10 m circle
        self.grow = p('grow', 0.0).value
        initial_file = os.path.expanduser(p('initial_file', '').value)
        self.boxes = []
        self.changed = False
        self.last_map = None
        if initial_file:
            self.load(initial_file)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, p('map_out_topic', '/map_nav').value, latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/tag_boxes', 10)
        self.create_subscription(OccupancyGrid, p('map_in_topic', '/map').value, self.on_map, latched)
        self.create_subscription(AprilTagDetectionArray, p('tag_topic', '/detections').value,
                                 self.on_detections, 10)
        self.pending = []   # (detection stamp, camera frame, tag id, time queued)
        self.create_timer(0.1, self.process_pending)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(
            f'Tag boxes -> {self.map_pub.topic_name}'
            + (f', saving to {self.output_file}' if self.output_file else ' (not saving)')
            + (f'; {len(self.boxes)} boxes loaded from {initial_file}' if initial_file else ''))

    # ---------------------------------------------------------------- input
    def on_detections(self, msg):
        # Look the tag up at the detection's own time, once TF has it: the latest transform of a
        # tag frame can be from an older sighting, and SLAM's map -> odom arrives a little later.
        now = self.get_clock().now()
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        self.pending += [(stamp, msg.header.frame_id, int(d.id), now)
                         for d in msg.detections if (not self.nested(d, msg.detections) if self.tags_on_walls
                                                     else int(d.id) in self.target_ids)]

    @staticmethod
    def nested(d, detections):
        """The small tag in the middle of another one (its ID can be any number)."""
        def holds(o):
            u, v = [c.x for c in o.corners], [c.y for c in o.corners]
            return min(u) < d.centre.x < max(u) and min(v) < d.centre.y < max(v)
        def width(t):
            return max(c.x for c in t.corners) - min(c.x for c in t.corners)
        return any(o is not d and width(o) > 2 * width(d) and holds(o) for o in detections)

    def process_pending(self):
        now, keep = self.get_clock().now(), []
        for item in self.pending:
            stamp, cam_frame, tag_id, queued = item
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, f'{self.frame_prefix}{tag_id}', stamp)
                cam = self.tf_buffer.lookup_transform(self.map_frame, cam_frame, stamp)
            except TransformException as e:
                if (now - queued).nanoseconds < 1e9:
                    keep.append(item)   # not there yet: try again; give up after 1 s
                else:
                    self.get_logger().warn(f'Dropped a sighting of tag {tag_id}: no pose for it after 1 s ({e})',
                                           throttle_duration_sec=2.0)
                continue
            self.add_detection(tf, cam, tag_id)
        self.pending = keep

    def add_detection(self, tf, cam, tag_id):
        t = tf.transform.translation
        c = cam.transform.translation
        if math.hypot(t.x - c.x, t.y - c.y) > MAX_DISTANCE:
            return
        normal = quat_to_matrix(tf.transform.rotation)[:, 2]   # tag z: out of the face
        if math.hypot(normal[0], normal[1]) < 0.5:
            return                                             # not upright: bad pose
        nyaw = math.atan2(normal[1], normal[0])
        bx, by = t.x - BOX_SIZE / 2 * math.cos(nyaw), t.y - BOX_SIZE / 2 * math.sin(nyaw)
        if self.tags_on_walls:
            # Very close up only the nested tag fits in the image. It is 5 times smaller than
            # assumed, so it is really 5 times closer: where a tag is known already.
            nx, ny = c.x + (t.x - c.x) / 5, c.y + (t.y - c.y) / 5
            if any(math.hypot(b.face()[0] - nx, b.face()[1] - ny) < 0.05 for b in self.boxes if tag_id not in b.tags):
                return
        box = min(self.boxes, key=lambda b: math.hypot(b.x - bx, b.y - by), default=None)
        partner = tag_id + 1 if tag_id % 2 else tag_id - 1
        mate = next((b for b in self.boxes if (partner in b.tags or tag_id in b.tags) and
                     math.hypot(b.x - bx, b.y - by) < SAME_PAIR), None)
        if self.tags_on_walls:   # papers back to back, or side by side, are different tags
            box = next((b for b in self.boxes if tag_id in b.tags), None)
        elif mate is not None and (box is None or math.hypot(box.x - bx, box.y - by) > SAME_BOX):
            box = mate
        elif box is None or math.hypot(box.x - bx, box.y - by) > SAME_BOX:
            box = None
        if box is None:
            box = Box()
            self.boxes.append(box)
            self.get_logger().info(f'New tag box at ({bx:.2f}, {by:.2f}) from tag {tag_id}')
        box.add(bx, by, nyaw, tag_id)
        self.changed = True
        if box.observations == 1:
            self.publish_map()   # now, not at the next 1 s timer tick

    def on_map(self, msg):
        self.last_map = msg
        self.publish_map()

    # --------------------------------------------------------------- output
    def confirmed(self):
        return [b for b in self.boxes if b.observations >= self.min_obs]

    def on_wall(self, box):
        """A paper on a wall, not a box: the map has a wall within 4 cm of the tag's face."""
        m = self.last_map
        x, y, h = box.face()
        for d in np.arange(-0.04, 0.041, m.info.resolution / 2):
            cx = int((x + d * math.cos(h) - m.info.origin.position.x) / m.info.resolution)
            cy = int((y + d * math.sin(h) - m.info.origin.position.y) / m.info.resolution)
            if 0 <= cx < m.info.width and 0 <= cy < m.info.height and m.data[cy * m.info.width + cx] >= 50:
                return True
        return False

    def publish_map(self):
        m = self.last_map
        if m is None:
            return
        out = OccupancyGrid()
        out.header, out.info = m.header, m.info
        grid = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        # Every box, from its first detection: the lidar can't see boxes, and waiting for
        # min_observations left the planner routing through one until just before contact (sim
        # arenas 3 and 6). A false box costs a detour; the survey file still needs min_observations.
        for b in self.boxes:
            if self.tags_on_walls and self.on_wall(b):
                continue
            # Cells whose centre is inside the box's square grown by a whole cell. The planner
            # measures clearance from cell centres, so the outermost marked centres must reach
            # the real edge; growing by half a cell left them up to 2.5 cm inside it, and a path
            # at the 0.11 m fallback clearance scraped the box (sim arena 3).
            h = BOX_SIZE / 2 + res
            r = int(math.ceil(h * math.sqrt(2) / res)) + 1  # window covers the rotated corners
            cx, cy = int((b.x - ox) / res), int((b.y - oy) / res)
            gy, gx = np.mgrid[max(cy - r, 0):min(cy + r + 1, m.info.height),
                              max(cx - r, 0):min(cx + r + 1, m.info.width)]
            dx, dy = ox + (gx + 0.5) * res - b.x, oy + (gy + 0.5) * res - b.y
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            inside = (np.abs(c * dx + s * dy) <= h) & (np.abs(-s * dx + c * dy) <= h)
            grid[gy[inside], gx[inside]] = 100
        if self.grow > 0:
            grid[dilate(grid >= 50, int(round(self.grow / res)))] = 100
        out.data = grid.ravel().tolist()
        self.map_pub.publish(out)

    def publish_markers(self):
        arr = MarkerArray()
        for k, b in enumerate(self.confirmed()):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type = self.map_frame, 'box', k, Marker.CUBE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = b.x, b.y, 0.06
            m.pose.orientation.z, m.pose.orientation.w = math.sin(b.yaw / 2), math.cos(b.yaw / 2)
            m.scale.x = m.scale.y = BOX_SIZE
            m.scale.z = 0.12
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 0.6
            arr.markers.append(m)
            t = Marker()
            t.header.frame_id, t.ns, t.id, t.type = self.map_frame, 'ids', k, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = b.x, b.y, 0.3
            t.pose.orientation.w = 1.0
            paper = self.tags_on_walls and self.last_map is not None and self.on_wall(b)
            t.text, t.scale.z = ('paper ' if paper else 'tags ') + '/'.join(str(i) for i in sorted(b.tags)), 0.07
            t.color.r, t.color.g, t.color.a = 1.0, 0.6, 1.0
            arr.markers.append(t)
        self.marker_pub.publish(arr)

    def on_timer(self):
        if self.changed:
            self.publish_map()
            self.save()
            self.changed = False
        self.publish_markers()

    # ----------------------------------------------------------------- file
    def tag_list(self):
        tags = []
        for b in self.confirmed():
            for tag_id, headings in sorted(b.tags.items()):
                tags.append({'id': int(tag_id), 'x': round(b.x, 3), 'y': round(b.y, 3),
                             'yaw': round(main_face(headings), 3), 'observations': len(headings),
                             'box_yaw': round(b.yaw, 3)})
        return sorted(tags, key=lambda t: t['id'])

    def save(self):
        if not self.output_file:
            return
        os.makedirs(os.path.dirname(os.path.abspath(self.output_file)), exist_ok=True)
        tmp = self.output_file + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write('# tag_mapper: x, y = box centre (map frame); yaw = heading the tag was seen from\n')
            yaml.safe_dump({'tags': self.tag_list()}, f, sort_keys=False)
        os.replace(tmp, self.output_file)   # never leave a half-written file

    def load(self, path):
        if not os.path.isfile(path):
            self.get_logger().warn(f'initial_file {path} not found; starting with no boxes')
            return
        with open(path, encoding='utf-8') as f:
            tags = (yaml.safe_load(f) or {}).get('tags', [])
        for t in tags:
            box = None if self.tags_on_walls else next(
                (b for b in self.boxes if math.hypot(b.x - t['x'], b.y - t['y']) < SAME_BOX), None)
            if box is None:
                box = Box()
                self.boxes.append(box)
            for _ in range(max(self.min_obs, 1)):
                box.add(float(t['x']), float(t['y']), float(t.get('box_yaw', t['yaw'] + math.pi)), int(t['id']))
            box.tags[int(t['id'])] = [float(t['yaw'])]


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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
