"""Self-check for the simulated tag boxes and camera: python3 sim/test_fake_camera.py
What the camera reads (range, field of view, viewing angle, walls, other boxes), the pose
format of the real apriltag_ros (mbot_rosbags tag_check), and that boxes stop the robot's
body but not the lidar."""
import math, os, sys, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_mbot_core import World, DiffDrive
from fake_camera import Box, SolidBoxes, visible_tags, camera_pose, MAX_RANGE

d = tempfile.mkdtemp()
img = np.full((150, 150), 254, np.uint8)          # 3 m x 3 m, origin (-1.5, -1.5), res 0.02
img[:, int((1.2 + 1.5) / 0.02)] = 0               # wall: vertical line at x = 1.2
open(f'{d}/w.pgm', 'wb').write(b'P5\n150 150\n255\n' + img.tobytes())
open(f'{d}/w.yaml', 'w').write('image: w.pgm\nresolution: 0.02\norigin: [-1.5, -1.5, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
w = World(f'{d}/w.yaml')


def seen(boxes, cx=0.0, cy=0.0, cth=0.0):
    return {t[0]: t for t in visible_tags(boxes, w, cx, cy, cth)}


def rpy(q):
    x, y, z, qw = q
    return (math.degrees(math.atan2(2 * (qw * x + y * z), 1 - 2 * (x * x + y * y))),
            math.degrees(math.asin(max(-1, min(1, 2 * (qw * y - z * x))))),
            math.degrees(math.atan2(2 * (qw * z + x * y), 1 - 2 * (y * y + z * z))))


# Competition box 0.55 m ahead: IDs alternate around it, so the side facing the camera (180 deg) is 1
box = Box(0.55, 0.0, 0, [1, 2, 1, 2])
s = seen([box])
assert set(s) == {1}, s                           # only the side towards the camera (sides at 90 deg are edge-on)
assert set(seen([Box(0.55, 0.0, 90, [1, 2, 1, 2])])) == {2}, "turned 90 deg: the other ID"
_, (x, y, z), q, corners = s[1]
assert abs(z - 0.50) < 1e-6 and abs(x) < 1e-6, (x, y, z)   # 0.55 - half the box
roll, pitch, yaw = rpy(q)                         # real: rpy ~ (180, 0, 0) straight on
assert abs(abs(roll) - 180) < 1e-6 and abs(pitch) < 1e-6 and abs(yaw) < 1e-6, (roll, pitch, yaw)
# Box to the camera's left: optical x negative (real tag_check: x -0.15 at z 0.47)
_, (x, y, z), _, _ = seen([Box(0.55, 0.15, 0, [None, None, 1, None])])[1]
assert x < -0.14 and abs(z - 0.50) < 1e-6, (x, z)
# Range: just inside / beyond MAX_RANGE
assert 1 in seen([Box(MAX_RANGE + 0.04, 0, 0, [None, None, 1, None])])
assert not seen([Box(MAX_RANGE + 0.07, 0, 0, [None, None, 1, None])])
# Field of view (59 deg): 25 deg off-axis ok, 35 deg not
assert 1 in seen([Box(0.6 * math.cos(math.radians(25)), 0.6 * math.sin(math.radians(25)), 25, [None, None, 1, None])])
assert not seen([Box(0.6 * math.cos(math.radians(35)), 0.6 * math.sin(math.radians(35)), 35, [None, None, 1, None])])
# Viewing angle: tag turned 50 deg readable, 70 deg not; turning shows up as pitch (real: 18..66)
_, _, q, _ = seen([Box(0.55, 0, 50, [None, None, 1, None])])[1]
assert abs(abs(rpy(q)[1]) - 50) < 1e-6, rpy(q)
assert not seen([Box(0.55, 0, 70, [None, None, 1, None])])
# Hidden behind the wall at x = 1.2 (camera beyond it, looking back), and behind another box
assert not seen([Box(0.9, 0, 0, [1, None, None, None])], cx=1.6, cth=math.pi)
assert not seen([Box(0.55, 0, 0, [None, None, 1, None]), Box(0.3, 0, 0, [None, 9, None, None])]), 'hidden by a box in between'
# Camera sits 5.8 cm ahead of the robot centre
assert camera_pose(0, 0, math.pi / 2) == (0.058 * math.cos(math.pi / 2), 0.058, math.pi / 2)

# Collisions: the body stops at a box; the lidar passes over it
solid = SolidBoxes(w, [box])
assert np.isinf(w.cast(0, 0, [0.0], 0.05, 1.0)[0]), 'lidar does not see the box'
r = DiffDrive(0, 0, 0, 1, 4, 10, 50, 0, 0, np.random.default_rng(0))
r.set_cmd(0.3, 0.0)
for _ in range(300): r.step(0.01, solid, 0.10)
assert r.bumped and abs(r.x - (0.55 - 0.05 - 0.10)) < 0.02, (r.bumped, r.x)
assert solid.boxes_touching(r.x + 0.01, r.y, 0.10) == ['1/2']
print('fake camera self-check OK; robot stopped at x = %.3f m in front of box 1/2' % r.x)
