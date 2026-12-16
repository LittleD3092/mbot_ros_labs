"""Self-check for mbot_competition's wall_checker (no robot or sim needed).

    source install/setup.bash && python3 sim/test_wall_checker.py

A 2 m x 1 m room with the camera in the middle looking along +x: the walls ahead within
range are checked, the ones behind are not, and the viewpoints for the rest sit in free
space at least CLEARANCE from the walls, facing unchecked walls.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

from mbot_competition import wall_checker as wc

RES = 0.05


def room():
    g = np.full((30, 50), -1, dtype=np.int8)      # 2.5 m x 1.5 m map, origin (0, 0)
    g[5:25, 5:45] = 0                               # free inside
    g[5:25, 5] = g[5:25, 44] = 100                  # walls x = 0.25..0.30 and 2.20..2.25
    g[5, 5:45] = g[24, 5:45] = 100                  # walls y = 0.25..0.30 and 1.20..1.25
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.resolution, m.info.width, m.info.height = RES, 50, 30
    m.info.origin.orientation.w = 1.0
    m.data = g.ravel().tolist()
    return m


def camera_at(node, x, y, yaw):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = 'map', 'camera'
    t.transform.translation.x, t.transform.translation.y = x, y
    # optical frame looking along yaw: z forward, x right, y down
    q = rpy_to_quat(-math.pi / 2, 0, yaw - math.pi / 2)
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    node.tf_buffer.set_transform_static(t, 'test')


def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def main():
    rclpy.init()
    node = wc.WallChecker()
    node.on_map(room())
    camera_at(node, 1.6, 0.75, 0.0)                 # 0.6 m from the +x wall, facing it
    node.look()
    seen = node.seen
    xs = lambda c: (c + 0.5) * RES
    assert seen[:, 44].sum() >= 8, 'the wall ahead should be checked'
    assert seen[:, 5].sum() == 0, 'the wall behind must not be checked'
    rows = np.nonzero(seen[:, 44])[0]
    assert all(abs(math.atan2((r + 0.5) * RES - 0.75, xs(44) - 1.6)) <= wc.HALF_FOV + 0.05 for r in rows)

    # Real arena: a crate 0.21 m away, 20 deg off the middle, has its tag cut off; 0.5 m away it doesn't
    view = lambda d, off: bool(node.in_view(0.0, 0.0, 0.0, d * math.cos(math.radians(off)), d * math.sin(math.radians(off))))
    node.floor_first = True
    assert not view(0.21, 0) and view(0.28, 10) and not view(0.28, 22) and view(0.5, 20) and not view(0.5, 26)
    node.floor_first = False

    node.publish_viewpoints()
    vps = [v[:3] for v in node.vps]
    first = list(vps)
    node.publish_viewpoints()
    assert [v[:3] for v in node.vps] == first, 'viewpoints keep their places between updates'
    assert vps, 'unchecked walls need viewpoints'
    g = node.grid
    for x, y, h in vps:
        r, c = int(y / RES), int(x / RES)
        assert 0 <= g[r, c] < wc.OCCUPIED, 'viewpoint in free space'
        occ = np.argwhere(g >= wc.OCCUPIED)
        d = np.hypot((occ[:, 1] + 0.5) * RES - x, (occ[:, 0] + 0.5) * RES - y).min()
        assert d >= wc.CLEARANCE - RES / 2, 'viewpoint keeps clear of the walls (%.2f)' % d
    # The middle of the room is floor to check too (away from the walls)
    assert node.floor_mask[14, 24] and not node.floor_mask[6, 24], "floor points: mid-room, not by a wall"
    assert not node.seen[14, 24], "the floor behind the camera is not checked"
    # Visiting the viewpoints (as exploration_node does, until none are left) checks every wall
    # inside the room and the floor
    visited = 0
    for _ in range(5):
        for x, y, h in [v[:3] for v in node.floor_vps + node.vps]:
            camera_at(node, x, y, h)
            node.look()
            visited += 1
        node.publish_viewpoints()
        if not node.vps:
            break
    w, f, u = node.walls(), node.floor_mask, node.unchecked()
    print('viewpoints visited: %d; walls checked %d of %d, floor %d of %d' % (
        visited, (w & ~u).sum(), w.sum(), (f & ~u).sum(), f.sum()))
    assert (w & ~u).sum() >= 0.9 * w.sum()  # the rest: corner pieces under MIN_CELLS, not worth a trip
    assert (f & ~u).sum() >= 0.9 * f.sum()
    assert not node.vps, 'no viewpoints left once the walls and floor are checked'
    # A single speck in the room is not a wall
    node.grid[15, 25] = 100
    assert not node.walls()[15, 25]
    # Tag pairs: a duplicate box (SLAM slip) doesn't count; a box seen from one side does
    from visualization_msgs.msg import Marker, MarkerArray

    def boxes(*labels):
        a = MarkerArray()
        for k, s in enumerate(labels):
            m = Marker()
            m.ns, m.id, m.text = 'ids', k, 'tags ' + s
            a.markers.append(m)
        return a
    node.on_tag_boxes(boxes('1/2', '2', '3/4', '5'))
    node.publish_viewpoints()
    assert not node.tags_found, '3 pairs (one box twice) is not all 4'
    node.on_tag_boxes(boxes('1/2', '2', '3/4', '5', '8'))
    node.seen[:] = False
    node.publish_viewpoints()
    assert node.tags_found and not node.vps, 'all 4 pairs: no viewpoints'
    # Event 3: both crates of every pair, in two places; one crate mapped twice isn't two
    def crates(*places):
        out = MarkerArray()
        for ids, x in places:
            out.markers.append(Marker(ns='ids', text=f'tags {ids}'))
            out.markers[-1].pose.position.x = x
        return out
    node.tags_found, node.required_pairs, node.boxes_per_pair = False, 2, 2
    node.on_tag_boxes(crates(('1/2', 0.0), ('3/4', 0.1), ('1', 1.0), ('3/4', 0.4)))
    assert not node.tags_found, '3/4 mapped twice, 0.3 m apart, is one crate'
    node.on_tag_boxes(crates(('1/2', 0.0), ('3/4', 0.1), ('1', 1.0), ('4', 1.1)))
    assert node.tags_found, 'both crates of both pairs found'
    # floor_first: the floor's viewpoints, and the walls' marked as for later
    node.tags_found, node.floor_first = False, True
    node.on_map(room())
    node.seen[:], node.vps, sent = False, [], []
    node.vp_pub.publish = sent.append
    node.publish_viewpoints()
    assert node.floor_vps and all(node.floor_mask[v[3], v[4]].all() for v in node.floor_vps), node.floor_vps
    assert node.vps and all(node.walls()[v[3], v[4]].all() for v in node.vps), node.vps
    assert [p.position.z > 0 for p in sent[0].poses] == [False] * len(node.floor_vps) + [True] * len(node.vps)
    # floor_first: a box hides what is behind it, also what counted as seen before it was found
    node.tags_found, node.found, node.boxes = False, [], []
    node.on_map(room())
    node.seen[:], node.cam = True, (0.6, 0.75)
    box = Marker(ns='box')
    box.pose.position.x, box.pose.position.y, box.pose.orientation.w = 1.2, 0.75, 1.0
    node.on_tag_boxes(MarkerArray(markers=[box]))
    node.on_map(room())
    behind, beside = node.to_rc(1.5, 0.75), node.to_rc(1.2, 1.1)
    assert not node.seen[behind] and node.seen[beside], 'hidden behind the box, seen beside it'
    node.on_map(room())
    node.seen[behind] = True
    node.on_map(room())
    assert node.seen[behind], 'a known box takes nothing back'

    # tags_on_walls: a paper shows on one side of a wall, and can't be read at a steep angle
    node.tags_on_walls, node.tags_found = True, False
    node.floor_first, node.boxes_per_pair, node.found, node.boxes = False, 1, [], []     # Event 2 again
    node.vps, node.floor_vps = [], []

    def look():
        for _ in range(wc.LOOKS):
            node.look()
    b = boxes('1', '2', '3')
    for m in b.markers[:2]:
        m.text = m.text.replace('tags', 'paper')
    node.required_pairs = 3
    node.on_tag_boxes(b)
    assert node.tags_found, 'two papers back to back and a box: three tags'
    node.tags_found = False
    node.on_tag_boxes(boxes('1', '2', '3'))
    assert not node.tags_found, 'three IDs on one box: one'
    m = room()
    g = np.array(m.data, dtype=np.int8).reshape(30, 50)
    g[5:25, 25] = 100                               # a thin wall in the middle, x = 1.25..1.30
    m.data = g.ravel().tolist()
    node.on_map(m)
    node.seen[:] = False
    camera_at(node, 0.8, 0.75, 0.0)                 # in the left half, facing it
    look()
    u = node.unchecked()
    assert not u[14, 24] and u[14, 26], 'the side looked at is checked, the other side is not'
    camera_at(node, 1.6, 0.45, 0.0)                 # along the bottom wall: too slanted to read
    look()
    assert node.unchecked()[6, 36:41].all() and not node.unchecked()[9, 43]
    node.publish_viewpoints()
    assert any(x > 1.3 and abs(math.cos(h) + 1) < 0.3 for x, _, h in [v[:3] for v in node.floor_vps + node.vps]), 'look at the other side'
    for _ in range(5):                              # looking where spots() says checks nearly everything
        for x, y, h in [v[:3] for v in node.floor_vps + node.vps]:
            camera_at(node, x, y, h)
            look()
        node.publish_viewpoints()
    assert node.unchecked().sum() < 0.1 * node.targets().sum()
    # The same with the map turned 36 deg against the walls (sim arena 9 missed two papers)
    yy, xx = np.mgrid[0:200, 0:200] * 0.02 + 0.01
    th = math.radians(36)
    u = math.cos(th) * (xx - 2) + math.sin(th) * (yy - 2)          # along the wall
    v = -math.sin(th) * (xx - 2) + math.cos(th) * (yy - 2)         # across it
    g = np.where((v > 0.30) & (v < 0.34), 100, np.where((np.abs(u) < 1.5) & (v > -0.5) & (v < 0.3), 0, -1))
    m = OccupancyGrid()
    m.info.resolution, m.info.width, m.info.height = 0.02, 200, 200
    m.info.origin.orientation.w = 1.0
    m.data = g.astype(np.int8).ravel().tolist()
    node.seen = None
    node.on_map(m)
    wall = np.any(node.wall_side, axis=0) & (np.abs(u) < 0.8)
    got = np.degrees(np.arctan2(node.wall_dir[1][wall], node.wall_dir[0][wall]))
    assert np.abs(got - 126).max() < 8, 'straight at the wall: 36 + 90 deg'
    for slant, seen in ((70, False), (0, True)):                    # 0.3 m from the wall, at u = 0
        node.seen[:] = False
        a = th + math.radians(90 - slant)
        camera_at(node, 2.0, 2.0, a)
        look()
        hit = node.seen & (np.abs(u - 0.3 * math.tan(math.radians(slant))) < 0.04) & wall
        assert hit.any() == seen, 'slanted %d deg' % slant
    # The competition's arena: its dead ends, and no other square (from the top left, as in sim/event2_photo.py)
    import tempfile
    import event2_photo
    from fake_mbot_core import World
    folder = tempfile.mkdtemp()
    event2_photo.main(folder)
    w = World(folder + '/world.yaml')
    m = OccupancyGrid()
    m.info.resolution, m.info.width, m.info.height = w.res, w.w, w.h
    m.info.origin.position.x, m.info.origin.position.y = w.ox, w.oy
    m.data = np.where(w.occupied, 100, np.where(w.blocked, -1, 0)).astype(np.int8).ravel().tolist()
    node.on_map(m)
    middle = lambda c, r: node.to_rc((c + 0.5 - event2_photo.START[0]) * event2_photo.SQUARE,
                                     (event2_photo.START[1] - r - 0.5) * event2_photo.SQUARE)
    dead = {(c, r) for c in range(5) for r in range(4) if node.dead[middle(c, r)]}
    assert dead == {(0, 0), (2, 0), (3, 0), (0, 2), (3, 3)}, dead
    node.publish_viewpoints()
    assert node.floor_vps and all(node.dead[v[3], v[4]].all() for v in node.floor_vps)
    print('wall_checker self-check OK')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
