"""Wall checker: which walls has the camera looked at, and where to look at the rest from.

The lidar maps a room long before the forward camera (about +-30 deg) has seen every part
of it, so a tag box beside the robot's path can be missed. This node marks each wall cell
of the SLAM map as checked once the camera has had it in view (within RANGE, within
HALF_FOV of the camera's heading, no wall in between). For the walls not checked yet it
publishes viewpoints on /wall_viewpoints: a free spot about VIEW_DISTANCE from the wall,
facing it, each covering as many unchecked walls as possible. exploration_node visits them
once the frontiers run out, then goes home (its return_after_sec keeps the run in time).
Once tag_mapper has confirmed boxes for required_pairs tag ID pairs (1/2, 3/4, ...), the
walls don't matter any more: no viewpoints are published, and the explorer just finishes
the frontiers. Pairs, not boxes: a SLAM slip can make tag_mapper add a duplicate box.
Event 3 has two crates with each pair (boxes_per_pair: 2): they must be APART from each other.

Walls stand for the floor next to them: looking at a wall from the room, the camera sweeps
the floor in between, so a box near it (or in a corridor) is seen too. Not the middle of a
big room, though (viewpoints stand 0.3-0.6 m from their wall): a box there was missed with
every wall checked (sim arena 1). So floor points at least FLOOR_MARGIN from any wall, every
FLOOR_STEP, are checked the same way.

With tags_on_walls (Event 2's default) a tag can be a paper on a wall: what must be seen is then
each side of a wall by itself, and from at most MAX_SLANT off straight on. A drive along a corridor
shows little of that, so the viewpoints are then spots to look around from, one heading after another.
Dead ends come first: the competition's arena had a tag in four of its five (photo of 2026-12-16).
"""
import math
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

RANGE = 0.8                     # m: tag_mapper uses detections up to 0.9 m
HALF_FOV = math.radians(25)     # camera is +-29.6 deg; the whole tag must be in the image ...
IMAGE_EDGE, TAG_HALF = math.radians(29.6), 0.04   # ... also up close (m): a crate 0.21 m away, 20 deg off, was
                                # ticked off in the real arena with its tag cut off by the image's edge
TOO_CLOSE = 0.27                # m: nearer than this to a crate's middle, the camera (3 cm above the floor) has its
                                # tag cut off at the top: 0.2 m away, the same crate was missed twice in the real arena
VIEW_DISTANCE = (0.30, 0.60)    # m: viewpoint distance from the wall it is for
CRATE_VIEW = 0.36               # m: the nearest with floor_first; the camera is 6 cm ahead of it
CLEARANCE = 0.15                # m: viewpoints this far from any wall (planner keeps 0.13)
OCCUPIED = 50                   # same thresholds as mbot_nav's ObstacleDistanceGrid
SEEN_SLACK = 2                  # cells: a wall cell counts as checked if one this close was seen
                                # (SLAM moves wall edges by a cell or two as it refines the map)
MIN_FLOOR = 2                   # floor points: a crate hides where this few are unseen (sim layout 9)
MIN_CELLS = 6                   # cells (30 cm of wall): less unchecked wall is not worth a trip
FLOOR_MARGIN = 0.25             # m: floor closer to a wall is covered by looking at the wall
SPOT_RANGE, SPOT_STEP = 0.6, 0.10   # m: tags_on_walls: look around at walls this close, from spots on this grid
LOOKS = 3                       # tags_on_walls: looks (5 a second) at a wall before it counts as seen:
                                # tag_mapper wants 3 sightings, and a fast turn blurs the image
HALF_IMAGE, HALF_TAG = math.radians(29.6), 0.045   # the camera's real half angle; m: half a tag's width
MAX_SLANT = math.radians(55)     # tags_on_walls: a tag is read up to 60 deg off straight on
FLOOR_STEP = 0.08               # m: floor point spacing (a box is 0.10 m)
CRATE_MARGIN = 0.10             # m: the same with floor_first: a crate's middle is at least this far from a wall
DEAD_END = 0.6                  # m: a wall within this in all directions but one opening (squares are 0.61 m) ...
OPENING = 0.3                   # ... which takes up less than this part of a turn (more: just beside a wall)
APART = 0.5                     # m: closer boxes with the same IDs may be one box, mapped twice


def dilate(mask, k):
    """Cells within k cells (a disk) of a True cell."""
    out = mask.copy()
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc <= k * k:
                out |= np.roll(np.roll(mask, dr, axis=0), dc, axis=1)
    return out


class WallChecker(Node):
    def __init__(self):
        super().__init__('wall_checker')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.camera_frame = self.declare_parameter('camera_frame', 'camera').value
        self.required_pairs = self.declare_parameter('required_pairs', 4).value
        self.tags_on_walls = self.declare_parameter('tags_on_walls', False).value
        self.wall_side = None   # tags_on_walls: per direction (+x, -x, +y, -y), free cells with a wall there
        self.wall_dir = None    # and per such cell, the unit vector straight at the wall (0, 0 at corners)
        self.boxes_per_pair = self.declare_parameter('boxes_per_pair', 1).value
        # Event 3's crates stand on open floor, not along walls: look at all the floor, then at the walls
        self.floor_first = self.declare_parameter('floor_first', False).value
        self.tags_found = False
        self.found, self.boxes = [], []     # boxes (x, y, yaw): as tag_mapper has them; in self.blocks
        self.blocks = None                  # what the camera can't see through: walls, and boxes with floor_first
        self.cam = None
        self.grid = self.info = None
        self.seen = self.looks = None
        self.floor_mask = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Working out viewpoints takes seconds, and look() must go on meanwhile. The map must not
        # change under either of them: on_map takes turns with the first, and locks out the second.
        self.lock = threading.Lock()
        slow = MutuallyExclusiveCallbackGroup()
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched, callback_group=slow)
        self.create_subscription(MarkerArray, '/tag_boxes', self.on_tag_boxes, 10)
        self.vp_pub = self.create_publisher(PoseArray, '/wall_viewpoints', latched)
        self.found_pub = self.create_publisher(Bool, '/all_tags_found', latched)
        self.create_timer(0.2, self.look)
        # spots() is quick, and exploration_node waits at each heading until it is dropped here
        self.create_timer(0.5 if self.tags_on_walls else 2.0, self.publish_viewpoints, callback_group=slow)
        self.create_timer(10.0, self.report)
        self.vps = []   # (x, y, heading, rows, cols): kept until most of its walls are checked
        self.floor_vps = []   # the ones to visit first: for the floor (floor_first), or dead ends (tags_on_walls)

    def on_tag_boxes(self, msg):
        """tag_mapper's confirmed boxes; their 'ids' labels read 'tags 1/2'."""
        self.found = [(m.pose.position.x, m.pose.position.y, 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w))
                      for m in msg.markers if m.ns == 'box']
        ids = [m for m in msg.markers if m.ns == 'ids']
        if self.tags_on_walls:   # every paper, but a box only once: it can show two IDs
            boxes = []
            for p in (m.pose.position for m in ids if not m.text.startswith('paper')):
                if all(math.hypot(p.x - q.x, p.y - q.y) > 0.3 for q in boxes):
                    boxes.append(p)
            found = len(boxes) + sum(m.text.startswith('paper') for m in ids)
        else:
            pairs = {}         # pair: places, APART from each other
            for m in ids:
                x, y = m.pose.position.x, m.pose.position.y
                for pair in {(int(i) + 1) // 2 for i in m.text.split()[-1].split('/')}:
                    places = pairs.setdefault(pair, [])
                    if all(math.hypot(x - p[0], y - p[1]) >= APART for p in places):
                        places.append((x, y))
            found = sum(len(places) >= self.boxes_per_pair for places in pairs.values())
        if not self.tags_found and found >= self.required_pairs:
            self.tags_found = True
            self.found_pub.publish(Bool(data=True))
            self.get_logger().info('All %d %s found: no more wall checks.' % (
                self.required_pairs, 'tags' if self.tags_on_walls else 'tag ID pairs'))

    def on_map(self, msg):
        with self.lock:
            self.new_map(msg)

    def new_map(self, msg):
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        if self.seen is None or self.seen.shape != grid.shape or \
                self.info.origin.position != msg.info.origin.position:
            self.seen = np.zeros(grid.shape, dtype=bool)
            self.looks = np.zeros(grid.shape, dtype=np.uint8)
            self.vps, self.floor_vps = [], []
            self.boxes = []
        self.grid, self.info = grid, msg.info
        self.floor_mask = self.floor()
        self.blocks = grid >= OCCUPIED
        if self.tags_on_walls:
            self.wall_side = self.sides()
            self.wall_dir = self.directions()
            self.dead = self.dead_ends()
        if self.floor_first:
            self.add_boxes()
        # A floor point stands for a crate's middle: a post must not hide half of its tag either
        self.wide = dilate(self.blocks, int(round(TAG_HALF / msg.info.resolution)))

    def add_boxes(self):
        """A crate can stand right behind another one (sim layout 9): boxes block the view too, and
        what a newly found one hides from here wasn't seen."""
        known, self.boxes = self.boxes, list(self.found)
        near_new = np.zeros(self.grid.shape, dtype=bool)
        k = int(round(0.5 / self.info.resolution))
        for x, y, yaw in self.boxes:
            row, col = self.to_rc(x, y)
            around = np.s_[max(row - k, 0):max(row + k, 0), max(col - k, 0):max(col + k, 0)]   # views
            rows, cols = np.indices(self.grid[around].shape)
            gx, gy = self.to_xy(rows + around[0].start, cols + around[1].start)
            dx, dy = gx - x, gy - y
            c, s = math.cos(yaw), math.sin(yaw)
            self.blocks[around] |= (np.abs(c * dx + s * dy) <= 0.05) & (np.abs(-s * dx + c * dy) <= 0.05)
            d = np.hypot(dx, dy)
            self.floor_mask[around] &= d > 0.14     # no other crate's middle closer than its diagonal
            if all(math.hypot(x - b[0], y - b[1]) > 0.10 for b in known):
                near_new[around] |= d < 0.5
        r, c = np.nonzero(near_new & self.seen)
        if r.size and self.cam:
            hidden = ~self.clear_line(*self.cam, *self.to_xy(r, c))
            self.seen[r[hidden], c[hidden]] = False

    # Map helpers: cell (row, col) <-> metres
    def to_xy(self, r, c):
        res = self.info.resolution
        return (self.info.origin.position.x + (c + 0.5) * res,
                self.info.origin.position.y + (r + 0.5) * res)

    def to_rc(self, x, y):
        res = self.info.resolution
        return (np.floor((y - self.info.origin.position.y) / res).astype(int),
                np.floor((x - self.info.origin.position.x) / res).astype(int))

    def walls(self):
        """Occupied cells with a free 4-neighbour and at least two occupied 8-neighbours: the
        faces of walls and posts, not single specks."""
        g = self.grid
        occ = g >= OCCUPIED
        n_occ = sum(np.roll(np.roll(occ, dr, axis=0), dc, axis=1).astype(np.int8)
                    for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc)
        free = (g >= 0) & (g < OCCUPIED)
        near_free = np.zeros_like(free)
        near_free[1:, :] |= free[:-1, :]
        near_free[:-1, :] |= free[1:, :]
        near_free[:, 1:] |= free[:, :-1]
        near_free[:, :-1] |= free[:, 1:]
        return occ & near_free & (n_occ >= 2)

    def sides(self):
        """Free cells with a wall next to them in +x, -x, +y, -y: a wall has two sides, and a
        paper on it shows on one."""
        free = (self.grid >= 0) & (self.grid < OCCUPIED)
        w = self.walls()
        return [free & np.roll(w, s, axis=a) for a, s in ((1, -1), (1, 1), (0, -1), (0, 1))]

    def directions(self):
        """The way straight at the wall for each free cell beside one, from a line through the wall
        cells within 10 cm. A map can be turned against the walls (the robot starts at any angle);
        their cells are stairs then, and the neighbours alone took any slant for straight on."""
        k = max(4, int(round(0.10 / self.info.resolution)))
        oy, ox = (a.ravel() for a in np.mgrid[-k:k + 1, -k:k + 1])
        rows, cols = np.nonzero(np.any(self.wall_side, axis=0))
        h, w = self.grid.shape
        near = self.walls()[np.clip(rows[:, None] + oy, 0, h - 1), np.clip(cols[:, None] + ox, 0, w - 1)]
        n = np.maximum(near.sum(axis=1), 1)
        mx, my = (near * ox).sum(axis=1) / n, (near * oy).sum(axis=1) / n
        xx, yy = (near * ox * ox).sum(axis=1) / n - mx * mx, (near * oy * oy).sum(axis=1) / n - my * my
        xy = (near * ox * oy).sum(axis=1) / n - mx * my
        across = 0.5 * np.arctan2(2 * xy, xx - yy) + math.pi / 2
        ux, uy = np.cos(across), np.sin(across)
        sign = np.where(ux * mx + uy * my < 0, -1.0, 1.0)
        spread = np.hypot(xx - yy, 2 * xy)
        straight = spread > 0.8 * (xx + yy)      # one line of cells, not a corner
        out = np.zeros((2, h, w))
        out[0, rows, cols], out[1, rows, cols] = ux * sign * straight, uy * sign * straight
        return out

    def dead_ends(self):
        """Cells in and around the middle of dead ends."""
        res = self.info.resolution
        out = np.zeros_like(self.blocks)
        clear = (self.grid >= 0) & ~dilate(self.blocks, int(round(0.20 / res)))
        rows, cols = (v[(v0 % 3 == 0) & (v1 % 3 == 0)] for v0, v1 in [np.nonzero(clear)] for v in (v0, v1))
        a, d = np.linspace(0, 2 * math.pi, 48, endpoint=False), np.arange(res, DEAD_END, res) / res
        r = np.clip(np.rint(rows[:, None, None] + np.sin(a)[:, None] * d).astype(int), 0, out.shape[0] - 1)
        c = np.clip(np.rint(cols[:, None, None] + np.cos(a)[:, None] * d).astype(int), 0, out.shape[1] - 1)
        is_open = ~self.blocks[r, c].any(axis=2)         # unknown counts as open
        openings = (is_open & ~np.roll(is_open, 1, axis=1)).sum(axis=1)
        dead = (openings == 1) & (is_open.mean(axis=1) < OPENING)
        out[rows[dead], cols[dead]] = True
        return dilate(out, int(round(0.25 / res)))

    def facing(self, rows, cols, dx, dy, d):
        """Looking along (dx, dy) (length d) at cells (rows, cols): floor, or a wall not too slanted."""
        least = math.cos(MAX_SLANT) * d
        ux, uy = self.wall_dir[0][rows, cols], self.wall_dir[1][rows, cols]
        corner = (ux == 0) & (uy == 0)
        ok = self.floor_mask[rows, cols] | (~corner & (ux * dx + uy * dy >= least))
        for side, ahead in zip(self.wall_side, (dx, -dx, dy, -dy)):
            ok = ok | (corner & side[rows, cols] & (ahead >= least))
        return ok

    def floor(self):
        """Free cells at least FLOOR_MARGIN (a square, cheaper than a disk) from any occupied
        or unknown cell, every FLOOR_STEP."""
        g = self.grid
        near = (g >= OCCUPIED) | (g < 0)
        margin = CRATE_MARGIN if self.floor_first else FLOOR_MARGIN
        for axis in (0, 1):
            grown = near.copy()
            for k in range(1, int(math.ceil(margin / self.info.resolution)) + 1):
                grown |= np.roll(near, k, axis=axis) | np.roll(near, -k, axis=axis)
            near = grown
        step = max(1, int(round(FLOOR_STEP / self.info.resolution)))
        lattice = np.zeros_like(near)
        lattice[::step, ::step] = True
        return ~near & lattice

    def targets(self):
        """What the camera must look at: wall faces and floor points."""
        return (np.any(self.wall_side, axis=0) if self.tags_on_walls else self.walls()) | self.floor_mask

    def unchecked(self):
        if not self.tags_on_walls:
            return (self.walls() & ~dilate(self.seen, SEEN_SLACK)) | (self.floor_mask & ~self.seen)
        free, near = (self.grid >= 0) & (self.grid < OCCUPIED), self.seen
        for _ in range(SEEN_SLACK):   # not through a thin wall to its other side
            near = dilate(near, 1) & free
        return self.targets() & ~self.seen & ~(near & ~self.floor_mask)

    def clear_line(self, x0, y0, x1, y1, blocks=None):
        """For each pair of points: no occupied cell on the line between them (the end cell,
        the wall being looked at, is left out). Arrays in, bool array out."""
        x0, y0, x1, y1 = np.broadcast_arrays(*(np.atleast_1d(np.asarray(v, float)) for v in (x0, y0, x1, y1)))
        d = np.hypot(x1 - x0, y1 - y0)
        n = int(np.ceil(RANGE * 1.2 / (self.info.resolution / 2)))
        t = np.linspace(0, 1, n)[None, :]
        stop = np.clip(1 - 0.75 * self.info.resolution / np.maximum(d, 1e-6), 0, 1)[:, None]
        ts = t * stop
        r, c = self.to_rc(x0[:, None] + ts * (x1 - x0)[:, None], y0[:, None] + ts * (y1 - y0)[:, None])
        h, w = self.grid.shape
        inside = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        occ = np.zeros(r.shape, dtype=bool)
        occ[inside] = (self.blocks if blocks is None else blocks)[r[inside], c[inside]]
        return ~occ.any(axis=1)

    def in_view(self, x, y, heading, wx, wy):
        """Walls (wx, wy) the camera at (x, y, heading) has in view, ignoring other walls."""
        dx, dy = wx - x, wy - y
        off = np.abs(np.arctan2(np.sin(np.arctan2(dy, dx) - heading), np.cos(np.arctan2(dy, dx) - heading)))
        d = np.hypot(dx, dy)
        if self.floor_first:     # Event 3's crates: the whole tag in the image, also up close
            tag = np.arctan2(TAG_HALF, np.maximum(d - 0.05, 0.001))      # half its width; on a box's face, 5 cm nearer
            return (d >= TOO_CLOSE) & (d <= RANGE) & (off <= np.minimum(HALF_FOV, IMAGE_EDGE - tag))
        ok = (d <= RANGE) & (off <= HALF_FOV)
        if self.tags_on_walls:   # and not too slanted to read a paper there
            whole = off <= HALF_IMAGE - np.arctan2(HALF_TAG, d)     # close up, less of the image fits a whole tag
            ok = ok & whole & self.facing(*self.to_rc(wx, wy), dx, dy, d)
        return ok

    def look(self):
        with self.lock:
            self.mark_seen()

    def mark_seen(self):
        if self.grid is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.camera_frame, rclpy.time.Time())
        except Exception:
            return
        t, q = tf.transform.translation, tf.transform.rotation
        # The camera frame is an optical frame: it looks along its z axis
        zx = 2 * (q.x * q.z + q.w * q.y)
        zy = 2 * (q.y * q.z - q.w * q.x)
        heading = math.atan2(zy, zx)
        self.cam = (t.x, t.y)
        rows, cols = np.nonzero(self.targets() & ~self.seen)
        if rows.size == 0:
            return
        wx, wy = self.to_xy(rows, cols)
        near = self.in_view(t.x, t.y, heading, wx, wy)
        if not near.any():
            return
        ok = self.clear_line(t.x, t.y, wx[near], wy[near])
        if self.floor_first:
            floor = self.floor_mask[rows[near], cols[near]]
            ok[floor] &= self.clear_line(t.x, t.y, wx[near][floor], wy[near][floor], self.wide)
        r, c = rows[near][ok], cols[near][ok]
        if self.tags_on_walls:
            self.looks[r, c] += 1
            enough = self.looks[r, c] >= LOOKS
            r, c = r[enough], c[enough]
        self.seen[r, c] = True

    def viewpoints(self, todo_mask, least=MIN_CELLS, blocks=None):
        """Greedy: for a wall in todo_mask, the free spot that sees the most of them. Returns
        (x, y, heading, rows, cols of the walls it covers); none for under `least`."""
        rows, cols = np.nonzero(todo_mask)
        if rows.size == 0:
            return []
        wx, wy = self.to_xy(rows, cols)
        g = self.grid
        res = self.info.resolution
        # Free cells at least CLEARANCE from any occupied cell
        blocked = dilate(self.blocks, int(math.ceil(CLEARANCE / res)))
        fr, fc = np.nonzero((g >= 0) & (g < OCCUPIED) & ~blocked)
        if fr.size == 0:
            return []
        fx, fy = self.to_xy(fr, fc)
        todo = np.ones(rows.size, dtype=bool)
        out = []
        while todo.any():
            i = np.flatnonzero(todo)[0]
            d = np.hypot(fx - wx[i], fy - wy[i])
            ring = np.flatnonzero((d >= (CRATE_VIEW if self.floor_first else VIEW_DISTANCE[0])) & (d <= VIEW_DISTANCE[1]))
            if ring.size:
                ring = ring[self.clear_line(fx[ring], fy[ring], wx[i], wy[i], blocks)]
            if ring.size == 0:
                todo[i] = False  # no free spot sees it (e.g. the outside of the arena wall)
                continue
            heads = np.arctan2(wy[i] - fy[ring], wx[i] - fx[ring])
            idx = np.flatnonzero(todo)
            best, best_n, best_k, best_cover = None, -1, None, None
            # The walls in view, ignoring others, is the most a spot can see: try the spots with the
            # most first, and stop once the rest can't win. look() can't run while this does.
            idx = idx[np.hypot(wx[idx] - wx[i], wy[idx] - wy[i]) <= RANGE + VIEW_DISTANCE[1]]
            dx, dy = wx[idx] - fx[ring][:, None], wy[idx] - fy[ring][:, None]
            dist = np.hypot(dx, dy)
            ahead = dx * np.cos(heads)[:, None] + dy * np.sin(heads)[:, None]
            most = ((dist <= RANGE) & (ahead >= math.cos(HALF_FOV) * dist - 1e-9)).sum(axis=1)
            for k_ring in np.argsort(-most, kind='stable'):
                if most[k_ring] < best_n:
                    break
                j, h = ring[k_ring], heads[k_ring]
                cover = self.in_view(fx[j], fy[j], h, wx[idx], wy[idx])
                if cover.any():  # count only what look() would mark: in view and in sight
                    k = np.flatnonzero(cover)
                    cover[k] = self.clear_line(fx[j], fy[j], wx[idx][k], wy[idx][k], blocks)
                n = cover.sum()
                if n > best_n or (n == best_n and k_ring < best_k):
                    best, best_n, best_k, best_cover = (fx[j], fy[j], h), n, k_ring, cover
            todo[idx[best_cover]] = False
            todo[i] = False
            if best_n >= least:
                k = idx[best_cover]
                out.append((*best, rows[k], cols[k]))
        return out

    def spots(self, todo_mask):
        """tags_on_walls: the free spot that sees the most of todo_mask when turning around, and so
        on; one viewpoint per heading needed there, in turning order, in the form of viewpoints()."""
        rows, cols = np.nonzero(todo_mask)
        g, res = self.grid, self.info.resolution
        free = (g >= 0) & (g < OCCUPIED) & ~dilate(g >= OCCUPIED, int(math.ceil(CLEARANCE / res)))
        step = max(1, int(round(SPOT_STEP / res)))
        fr, fc = np.nonzero(free)
        on_grid = (fr % step == 0) & (fc % step == 0)
        fr, fc = fr[on_grid], fc[on_grid]
        if rows.size == 0 or fr.size == 0:
            return []
        wx, wy = self.to_xy(rows, cols)
        fx, fy = self.to_xy(fr, fc)
        dx, dy = wx - fx[:, None], wy - fy[:, None]       # spots x targets
        d = np.hypot(dx, dy)
        cover = self.facing(rows, cols, dx, dy, d) & (d <= SPOT_RANGE) & (d >= 0.1)
        s, t = np.nonzero(cover)
        cover[s, t] = self.clear_line(fx[s], fy[s], wx[t], wy[t])
        out = []
        while True:
            n = cover.sum(axis=1)
            s = int(np.argmax(n))
            if n[s] < MIN_CELLS:
                return out
            t = np.flatnonzero(cover[s])
            cover[:, t] = False
            a = np.sort(np.arctan2(dy[s, t], dx[s, t]))
            order = np.argsort(np.arctan2(dy[s, t], dx[s, t]))
            gaps = np.diff(np.append(a, a[0] + 2 * math.pi))
            first = (int(np.argmax(gaps)) + 1) % a.size      # start after the widest gap
            a, t = np.roll(a, -first), t[np.roll(order, -first)]
            a = a[0] + (a - a[0]) % (2 * math.pi)
            while a.size:
                k = int(np.searchsorted(a, a[0] + 1.6 * HALF_FOV, side='right'))
                if k >= MIN_CELLS:
                    out.append((fx[s], fy[s], (a[0] + a[k - 1]) / 2, rows[t[:k]], cols[t[:k]]))
                a, t = a[k:], t[k:]

    def update_viewpoints(self, vps, todo, least=MIN_CELLS, blocks=None):
        """Keep the viewpoints whose targets are still mostly in todo (stable positions, so
        exploration_node can tell when the one it is driving to is done), add new ones for
        those no viewpoint covers yet."""
        kept = []
        for v in vps:
            left = todo[v[3], v[4]].sum()
            if left >= least and left >= 0.3 * len(v[3]):
                kept.append(v)
        free = todo.copy()
        for v in kept:
            free[v[3], v[4]] = False
        return kept + (self.spots(free) if self.tags_on_walls else self.viewpoints(free, least, blocks))

    def publish_viewpoints(self):
        if self.grid is None:
            return
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.tags_found:
            self.vps, self.floor_vps = [], []
            self.vp_pub.publish(msg)
            return
        if self.floor_first:
            self.floor_vps = self.update_viewpoints(self.floor_vps, self.floor_mask & ~self.seen, MIN_FLOOR, self.wide)
            self.vps = self.update_viewpoints(self.vps, self.walls() & ~dilate(self.seen, SEEN_SLACK))
        elif self.tags_on_walls:
            todo = self.unchecked()
            self.floor_vps = self.update_viewpoints(self.floor_vps, todo & self.dead)
            self.vps = self.update_viewpoints(self.vps, todo & ~self.dead)
        else:
            self.vps = self.update_viewpoints(self.vps, self.unchecked())
        # exploration_node leaves the ones with z > 0 until it has mapped, and can reach none of the others
        later = 0.05
        for z, (x, y, h, _, _) in [(0.0, v) for v in self.floor_vps] + [(later, v) for v in self.vps]:
            p = Pose()
            p.position.z = z
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.z, p.orientation.w = math.sin(h / 2), math.cos(h / 2)
            msg.poses.append(p)
        self.vp_pub.publish(msg)

    def report(self):
        if self.grid is None:
            return
        with self.lock:
            f, u = self.floor_mask, self.unchecked()
            w = self.targets() & ~f if self.tags_on_walls else self.walls()
        self.get_logger().info('Walls checked by the camera: %d of %d cells, floor %d of %d points; %d viewpoints left' % (
            (w & ~u).sum(), w.sum(), (f & ~u).sum(), f.sum(), len(self.floor_vps) + len(self.vps)))


def main(args=None):
    rclpy.init(args=args)
    node = WallChecker()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(3))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
