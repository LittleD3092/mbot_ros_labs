"""Self-check for mbot_competition's tag_mapper face heading and box matching (no robot or sim needed).

    source install/setup.bash && python3 sim/test_tag_mapper.py

Each tag ID is on two opposite faces of its box; the patrol must approach one of them, not the
average of both (which points at the other ID's face).
"""
import math

from mbot_competition.tag_mapper import main_face

# 3 sightings of one face, 2 of the opposite one: the first face
assert abs(main_face([0.05, -0.05, 0.0, math.pi - 0.02, math.pi + 0.03])) < 0.05
# around +-180 deg
assert abs(abs(main_face([math.pi, -math.pi + 0.01])) - math.pi) < 0.02

# Box matching: the other face's tag (pair partner) joins its box even 12 cm off; another
# pair's tag that close is a new box
import rclpy
from geometry_msgs.msg import TransformStamped
from mbot_competition.tag_mapper import TagMapper


def tf_at(x, y, normal_x):
    """A pose at (x, y) whose z axis points along +x (normal_x > 0) or -x."""
    t = TransformStamped()
    t.transform.translation.x, t.transform.translation.y = x, y
    s = math.sqrt(0.5) * (1 if normal_x > 0 else -1)
    t.transform.rotation.y, t.transform.rotation.w = s, math.sqrt(0.5)
    return t


rclpy.init()
node = TagMapper()
cam = tf_at(0.5, 0.0, 1)
node.add_detection(tf_at(1.05, 0.0, 1), cam, 3)     # box centre (1.00, 0)
node.add_detection(tf_at(1.07, 0.0, -1), cam, 4)    # its other face, estimate (1.12, 0)
assert len(node.boxes) == 1 and set(node.boxes[0].tags) == {3, 4}, 'tag 4 joins tag 3\'s box'
node.add_detection(tf_at(1.25, 0.0, -1), cam, 3)    # tag 3 again, 0.2 m off: same box (IDs are unique)
assert len(node.boxes) == 1
node.add_detection(tf_at(1.05, 0.12, 1), cam, 5)    # another pair 12 cm away: its own box
assert len(node.boxes) == 2
node.destroy_node()

# tags_on_walls: every ID is its own place, and only a box goes into the map
from types import SimpleNamespace as NS

from nav_msgs.msg import OccupancyGrid

node = TagMapper()
node.tags_on_walls = True
grid = OccupancyGrid()
grid.info.resolution, grid.info.width, grid.info.height = 0.02, 100, 50
grid.data = [100 if c in (50, 51) else 0 for _ in range(50) for c in range(100)]   # wall x = 1.00..1.04
node.last_map = grid
out = []
node.map_pub = NS(publish=out.append)
for _ in range(3):
    node.add_detection(tf_at(0.99, 0.5, -1), tf_at(0.5, 0.5, 1), 401)    # papers back to back
    node.add_detection(tf_at(1.05, 0.5, 1), tf_at(1.5, 0.5, 1), 402)
    node.add_detection(tf_at(1.05, 0.65, 1), tf_at(1.5, 0.65, 1), 20)
assert [sorted(b.tags) for b in node.boxes] == [[401], [402], [20]]
node.publish_map()
assert list(out[-1].data) == list(grid.data), 'papers are not obstacles'
node.add_detection(tf_at(1.40, 0.5, 1), tf_at(1.8, 0.5, 1), 7)           # a box in the open
assert sum(v == 100 for v in out[-1].data) > 100 + 30, 'a box is an obstacle'
# The nested tag alone, from 0.1 m: it looks 5 times further away. Not a new place.
node.add_detection(tf_at(0.89 + 0.5, 0.5, -1), tf_at(0.89, 0.5, 1), 33)
assert len(node.boxes) == 4


def det(i, u, half):
    return NS(id=i, centre=NS(x=u, y=100.0), corners=[NS(x=u + a * half, y=100.0 + b * half)
                                                      for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


big, small, other = det(5, 100.0, 50.0), det(50, 101.0, 10.0), det(50, 300.0, 45.0)
assert [TagMapper.nested(d, [big, small, other]) for d in (big, small, other)] == [False, True, False]
node.destroy_node()
rclpy.shutdown()
print('tag_mapper self-check OK')
