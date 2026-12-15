"""Simulated tag boxes and camera + apriltag_ros, for fake_mbot.py.

Boxes (the competition's tag boxes: 10 cm cube on a 1.8 cm pallet, 11.8 cm tall) are
below the lidar (~18 cm), so they are solid for the robot's body but not in the lidar's
world. The camera reports what the real camera + apriltag_ros would: each tag it can
read, with its pose in the camera's optical frame (as the TF camera -> tagCustom48h12:<id>)
and a /detections entry.

Boxes file (world coordinates of the map YAML, like start_x / start_y):

  boxes:
    - {x: 1.20, y: 0.50, yaw: 0, faces: [1, 2, 1, 2]}

faces: the tag ID on each side, starting with the side facing yaw and going anticlockwise
(yaw, yaw + 90, yaw + 180, yaw + 270 deg). The competition boxes carry two IDs, each on two
opposite sides: [1, 2, 1, 2]. Use null for a side without a tag.
A paper on a wall: {x: 1.20, y: 0.50, yaw: 0, paper: 7} (x, y = the tag's centre, yaw = out of the wall).

Camera numbers measured on the robot (mbot_rosbags tag_check, 2026-12-12): mount from
/tf_static, intrinsics from /camera/camera_info, range / angle / noise from the detections.
"""
import math

import numpy as np
import yaml

BOX_SIZE = 0.10                 # m, square
TAG_HEIGHT = 0.018 + BOX_SIZE / 2   # tag centre above the floor (pallet + half the box)
TAG_SIZE = 0.054                # m, detection size of the 90 mm printed Custom48h12 tag (6 of 10 cells)

BASE_LINK_Z = 0.042
CAM_X, CAM_Z = 0.058, 0.029     # base_link -> camera
CAM_HEIGHT = BASE_LINK_Z + CAM_Z
WIDTH, HEIGHT = 640, 480
FX, FY, CX, CY = 563.5, 561.6, 323.2, 242.3
MAX_RANGE = 1.0                 # m: last detection at ~1.05 m straight on
MAX_VIEW_ANGLE = math.radians(60)   # between the tag's normal and the line to the camera
POS_NOISE = 0.003               # m, 1-sigma per axis
ANGLE_NOISE = math.radians(1.0)


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


# base_link -> camera rotation, as in the real URDF: rpy (-90, 0, -90) deg (optical frame)
CAM_QUAT = rpy_to_quat(-math.pi / 2, 0.0, -math.pi / 2)


def matrix_to_quat(m):
    """Rotation matrix (3x3) -> quaternion (x, y, z, w)."""
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + m[i][i] - m[j][j] - m[k][k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j][i] + m[i][j]) / s
    q[k] = (m[k][i] + m[i][k]) / s
    q[3] = (m[k][j] - m[j][k]) / s
    return tuple(q)


class Box:
    z = 0.0   # bottom above the floor: physics_mbot.py raises and stacks them
    tag_shift = 0.0   # m: tags glued on this far right of the middle (seen from the front)

    def __init__(self, x, y, yaw_deg, faces, half=BOX_SIZE / 2):
        self.half = half     # 0: a paper, nothing to bump into
        self.x, self.y, self.yaw = float(x), float(y), math.radians(float(yaw_deg))
        # (tag id, side direction relative to yaw), one per side that has a tag
        self.tags = [(int(i), k * math.pi / 2) for k, i in enumerate(faces) if i is not None]
        self.name = '/'.join(str(i) for i in sorted({i for i, _ in self.tags}))

    def contains(self, x, y, margin=0.0):
        """True where (x, y) (arrays ok) is inside the box's square, grown by margin."""
        dx, dy = np.asarray(x) - self.x, np.asarray(y) - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        if not self.half:
            return np.zeros(np.broadcast(dx, dy).shape, dtype=bool)
        h = BOX_SIZE / 2 + margin
        return (np.abs(c * dx + s * dy) <= h) & (np.abs(-s * dx + c * dy) <= h)


def load_boxes(path):
    if not path:
        return []
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    boxes = [Box(b['x'], b['y'], b.get('yaw', 0.0), b.get('faces', [b.get('paper')]),
                 0.0 if 'paper' in b else BOX_SIZE / 2) for b in data.get('boxes', [])]
    for box, b in zip(boxes, data.get('boxes', [])):
        box.movable = b.get('movable', True)     # Event 3: a green crate (physics_mbot.py colours it)
    return boxes


class SolidBoxes:
    """The world as the robot's body meets it: walls plus boxes. Use for collisions only;
    the lidar casts against the plain World (it passes over the boxes)."""

    def __init__(self, world, boxes):
        self.world, self.boxes = world, boxes

    def __getattr__(self, name):
        return getattr(self.world, name)

    def box_at(self, x, y):
        out = np.zeros(np.shape(x), dtype=bool)
        for b in self.boxes:
            out |= b.contains(x, y)
        return out

    def is_blocked(self, x, y):
        return self.world.is_blocked(x, y) | self.box_at(x, y)

    def collides(self, x, y, radius):
        pts = [(x, y)]
        for r in (radius * 0.5, radius):
            n = max(8, int(2 * math.pi * r / self.world.res))
            a = np.linspace(0, 2 * math.pi, n, endpoint=False)
            pts.append((x + r * np.cos(a), y + r * np.sin(a)))
        return any(bool(np.any(self.is_blocked(px, py))) for px, py in pts)

    def boxes_touching(self, x, y, radius):
        return [b.name for b in self.boxes if b.contains(x, y, margin=radius)]


def camera_pose(rx, ry, rth):
    """World (x, y, heading) of the camera for a robot at (rx, ry, rth)."""
    return rx + CAM_X * math.cos(rth), ry + CAM_X * math.sin(rth), rth


def visible_tags(boxes, world, cx, cy, cth, rng=None):
    """Tags the camera at (cx, cy) facing cth can read: list of
    (id, (x, y, z) in the optical frame, quaternion (x, y, z, w), corners [(u, v)] * 4)."""
    out = []
    f = np.array([math.cos(cth), math.sin(cth)])
    r = np.array([math.sin(cth), -math.cos(cth)])    # camera's right = optical x
    for box in boxes:
        for tag_id, face in box.tags:
            a = box.yaw + face
            n = np.array([math.cos(a), math.sin(a)])          # out of the tag's face
            c = np.array([box.x, box.y]) + box.half * n + box.tag_shift * np.array([-n[1], n[0]])   # tag centre
            v = c - np.array([cx, cy])
            d2 = float(np.linalg.norm(v))
            z, x, y = float(v @ f), float(v @ r), CAM_HEIGHT - TAG_HEIGHT - box.z   # optical y points down
            if z < 0.05 or math.sqrt(d2 * d2 + y * y) > MAX_RANGE:
                continue
            if -(n @ v) / d2 < math.cos(MAX_VIEW_ANGLE):
                continue
            # Whole tag inside the image (width foreshortened by the viewing angle)
            u, w = CX + FX * x / z, CY + FY * y / z
            hu = TAG_SIZE / 2 * FX / z * (-(n @ v) / d2)
            hv = TAG_SIZE / 2 * FY / z
            if u - hu < 0 or u + hu > WIDTH or w - hv < 0 or w + hv > HEIGHT:
                continue
            # Line of sight: no wall, and no other box, in between
            # (to the printed tag's left, middle and right, and bottom, middle and top: hiding a part is enough)
            hidden = False
            for side in (-0.045, 0.0, 0.045):
                w2 = v + side * np.array([-n[1], n[0]])
                far = float(np.linalg.norm(w2))
                if np.isfinite(world.cast(cx, cy, [math.atan2(w2[1], w2[0])], 0.0, max(far - 0.03, 0.0))[0]):
                    hidden = True
                    break
                ts = np.linspace(0.0, 1.0, max(2, int(far / 0.01)))[:-3]
                px, py = cx + ts * w2[0], cy + ts * w2[1]
                if any(np.any(b.contains(px, py) & (h >= b.z) & (h <= b.z + 0.018 + BOX_SIZE))
                       for b in boxes if b is not box for top in (-0.045, 0.0, 0.045)
                       for h in [CAM_HEIGHT + (box.z + TAG_HEIGHT + top - CAM_HEIGHT) * ts]):
                    hidden = True
                    break
            if hidden:
                continue
            if rng is not None:
                x, y, z = (q + rng.normal(0.0, POS_NOISE) for q in (x, y, z))
                a += rng.normal(0.0, ANGLE_NOISE)
                n = np.array([math.cos(a), math.sin(a)])
            # Tag axes (world): z out of the face, y up, x = y cross z. Optical axes (world):
            # x = camera right, y = down, z = forward. Rotation tag -> optical: R[i][j] = O_i . T_j
            T = [np.array([-n[1], n[0], 0.0]), np.array([0.0, 0.0, 1.0]), np.array([n[0], n[1], 0.0])]
            O = [np.array([r[0], r[1], 0.0]), np.array([0.0, 0.0, -1.0]), np.array([f[0], f[1], 0.0])]
            R = [[float(O[i] @ T[j]) for j in range(3)] for i in range(3)]
            corners = [(u - hu, w + hv), (u + hu, w + hv), (u + hu, w - hv), (u - hu, w - hv)]
            out.append((tag_id, (x, y, z), matrix_to_quat(R), corners))
    return out
