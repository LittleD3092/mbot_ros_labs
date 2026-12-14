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

Walls stand for the floor next to them: looking at a wall from the room, the camera sweeps
the floor in between, so a box near it (or in a corridor) is seen too. Not the middle of a
big room, though (viewpoints stand 0.3-0.6 m from their wall): a box there was missed with
every wall checked (sim arena 1). So floor points at least FLOOR_MARGIN from any wall, every
FLOOR_STEP, are checked the same way.

With tags_on_walls (Event 2's default) a tag can be a paper on a wall: what must be seen is then
each side of a wall by itself, and from at most MAX_SLANT off straight on. A drive along a corridor
shows little of that, so the viewpoints are then spots to look around from, one heading after another.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

RANGE = 0.8                     # m: tag_mapper uses detections up to 0.9 m
HALF_FOV = math.radians(25)     # camera is +-29.6 deg; the whole tag must be in the image
VIEW_DISTANCE = (0.30, 0.60)    # m: viewpoint distance from the wall it is for
CLEARANCE = 0.15                # m: viewpoints this far from any wall (planner keeps 0.13)
OCCUPIED = 50                   # same thresholds as mbot_nav's ObstacleDistanceGrid
SEEN_SLACK = 2                  # cells: a wall cell counts as checked if one this close was seen
                                # (SLAM moves wall edges by a cell or two as it refines the map)
MIN_CELLS = 6                   # cells (30 cm of wall): less unchecked wall is not worth a trip
FLOOR_MARGIN = 0.25             # m: floor closer to a wall is covered by looking at the wall
SPOT_RANGE, SPOT_STEP = 0.6, 0.10   # m: tags_on_walls: look around at walls this close, from spots on this grid
LOOKS = 3                       # tags_on_walls: looks (5 a second) at a wall before it counts as seen:
                                # tag_mapper wants 3 sightings, and a fast turn blurs the image
HALF_IMAGE, HALF_TAG = math.radians(29.6), 0.045   # the camera's real half angle; m: half a tag's width
MAX_SLANT = math.radians(55)     # tags_on_walls: a tag is read up to 60 deg off straight on
FLOOR_STEP = 0.08               # m: floor point spacing (a box is 0.10 m)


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
        self.tags_found = False
        self.grid = self.info = None
        self.seen = self.looks = None
        self.floor_mask = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(MarkerArray, '/tag_boxes', self.on_tag_boxes, 10)
        self.vp_pub = self.create_publisher(PoseArray, '/wall_viewpoints', latched)
        self.create_timer(0.2, self.look)
        # spots() is quick, and exploration_node waits at each heading until it is dropped here
        self.create_timer(0.5 if self.tags_on_walls else 2.0, self.publish_viewpoints)
        self.create_timer(10.0, self.report)
        self.vps = []   # (x, y, heading, rows, cols): kept until most of its walls are checked

    def on_tag_boxes(self, msg):
        """tag_mapper's confirmed boxes; their 'ids' labels read 'tags 1/2'."""
        pairs = {(int(i) + 1) // 2 for m in msg.markers if m.ns == 'ids'
                 for i in m.text.split()[-1].split('/')}
        if self.tags_on_walls:   # every paper, but a box only once: it can show two IDs
            ids = [m for m in msg.markers if m.ns == 'ids']
            pairs = [m.pose.position for m in ids if m.text.startswith('paper')]
            boxes = []
            for p in (m.pose.position for m in ids if not m.text.startswith('paper')):
                if all(math.hypot(p.x - q.x, p.y - q.y) > 0.3 for q in boxes):
                    boxes.append(p)
            pairs += boxes
        if not self.tags_found and len(pairs) >= self.required_pairs:
            self.tags_found = True
            self.get_logger().info('All %d %s found: no more wall checks.' % (
                self.required_pairs, 'tags' if self.tags_on_walls else 'tag ID pairs'))

    def on_map(self, msg):
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        if self.seen is None or self.seen.shape != grid.shape or \
                self.info.origin.position != msg.info.origin.position:
            self.seen = np.zeros(grid.shape, dtype=bool)
            self.looks = np.zeros(grid.shape, dtype=np.uint8)
            self.vps = []
        self.grid, self.info = grid, msg.info
        self.floor_mask = self.floor()
        if self.tags_on_walls:
            self.wall_side = self.sides()
            self.wall_dir = self.directions()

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
        for axis in (0, 1):
            grown = near.copy()
            for k in range(1, int(math.ceil(FLOOR_MARGIN / self.info.resolution)) + 1):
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

    def clear_line(self, x0, y0, x1, y1):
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
        occ[inside] = self.grid[r[inside], c[inside]] >= OCCUPIED
        return ~occ.any(axis=1)

    def in_view(self, x, y, heading, wx, wy):
        """Walls (wx, wy) the camera at (x, y, heading) has in view, ignoring other walls."""
        dx, dy = wx - x, wy - y
        off = np.abs(np.arctan2(np.sin(np.arctan2(dy, dx) - heading), np.cos(np.arctan2(dy, dx) - heading)))
        d = np.hypot(dx, dy)
        ok = (d <= RANGE) & (off <= HALF_FOV)
        if self.tags_on_walls:   # and not too slanted to read a paper there
            whole = off <= HALF_IMAGE - np.arctan2(HALF_TAG, d)     # close up, less of the image fits a whole tag
            ok = ok & whole & self.facing(*self.to_rc(wx, wy), dx, dy, d)
        return ok

    def look(self):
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
        rows, cols = np.nonzero(self.targets() & ~self.seen)
        if rows.size == 0:
            return
        wx, wy = self.to_xy(rows, cols)
        near = self.in_view(t.x, t.y, heading, wx, wy)
        if not near.any():
            return
        ok = self.clear_line(t.x, t.y, wx[near], wy[near])
        r, c = rows[near][ok], cols[near][ok]
        if self.tags_on_walls:
            self.looks[r, c] += 1
            enough = self.looks[r, c] >= LOOKS
            r, c = r[enough], c[enough]
        self.seen[r, c] = True

    def viewpoints(self, todo_mask):
        """Greedy: for a wall in todo_mask, the free spot that sees the most of them. Returns
        (x, y, heading, rows, cols of the walls it covers); none for under MIN_CELLS."""
        rows, cols = np.nonzero(todo_mask)
        if rows.size == 0:
            return []
        wx, wy = self.to_xy(rows, cols)
        g = self.grid
        res = self.info.resolution
        # Free cells at least CLEARANCE from any occupied cell
        blocked = dilate(g >= OCCUPIED, int(math.ceil(CLEARANCE / res)))
        fr, fc = np.nonzero((g >= 0) & (g < OCCUPIED) & ~blocked)
        if fr.size == 0:
            return []
        fx, fy = self.to_xy(fr, fc)
        todo = np.ones(rows.size, dtype=bool)
        out = []
        while todo.any():
            i = np.flatnonzero(todo)[0]
            d = np.hypot(fx - wx[i], fy - wy[i])
            ring = np.flatnonzero((d >= VIEW_DISTANCE[0]) & (d <= VIEW_DISTANCE[1]))
            if ring.size:
                ring = ring[self.clear_line(fx[ring], fy[ring], wx[i], wy[i])]
            if ring.size == 0:
                todo[i] = False  # no free spot sees it (e.g. the outside of the arena wall)
                continue
            heads = np.arctan2(wy[i] - fy[ring], wx[i] - fx[ring])
            idx = np.flatnonzero(todo)
            best, best_n, best_cover = None, -1, None
            for j, h in zip(ring, heads):
                cover = self.in_view(fx[j], fy[j], h, wx[idx], wy[idx])
                if cover.any():  # count only what look() would mark: in view and in sight
                    k = np.flatnonzero(cover)
                    cover[k] = self.clear_line(fx[j], fy[j], wx[idx][k], wy[idx][k])
                if cover.sum() > best_n:
                    best, best_n, best_cover = (fx[j], fy[j], h), cover.sum(), cover
            todo[idx[best_cover]] = False
            todo[i] = False
            if best_n >= MIN_CELLS:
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

    def publish_viewpoints(self):
        if self.grid is None:
            return
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.tags_found:
            self.vps = []
            self.vp_pub.publish(msg)
            return
        # Keep the viewpoints whose walls are still mostly unchecked (stable positions, so
        # exploration_node can tell when the one it is driving to is done), add new ones for
        # unchecked walls no viewpoint covers yet.
        todo = self.unchecked()
        kept = []
        for v in self.vps:
            left = todo[v[3], v[4]].sum()
            if left >= MIN_CELLS and left >= 0.3 * len(v[3]):
                kept.append(v)
        free = todo.copy()
        for v in kept:
            free[v[3], v[4]] = False
        self.vps = kept + (self.spots(free) if self.tags_on_walls else self.viewpoints(free))
        for x, y, h, _, _ in self.vps:
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.z, p.orientation.w = math.sin(h / 2), math.cos(h / 2)
            msg.poses.append(p)
        self.vp_pub.publish(msg)

    def report(self):
        if self.grid is None:
            return
        f, u = self.floor_mask, self.unchecked()
        w = self.targets() & ~f if self.tags_on_walls else self.walls()
        self.get_logger().info('Walls checked by the camera: %d of %d cells, floor %d of %d points; %d viewpoints left' % (
            (w & ~u).sum(), w.sum(), (f & ~u).sum(), f.sum(), len(self.vps)))


def main(args=None):
    rclpy.init(args=args)
    node = WallChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
