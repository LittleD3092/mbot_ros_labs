"""Self-check for fake_camera: a tag with a part hidden behind another box isn't read. python3 sim/test_hidden_tag.py"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_camera


class Open:                                     # no walls
    def cast(self, x, y, angles, *_):
        return np.full(len(angles), np.inf)


def reads(side):
    """Tag 1 at 0.70 m straight ahead, a box 0.30 m in front of it, `side` m off the line."""
    boxes = [fake_camera.Box(0.75, 0.0, 180, [1, 2, 1, 2]), fake_camera.Box(0.40, side, 180, [3, 4, 3, 4])]
    return 1 in [t[0] for t in fake_camera.visible_tags(boxes, Open(), 0.0, 0.0, 0.0)]


seen = {mm: reads(mm / 1000) for mm in range(-120, 121, 10)}
print('box in front, read with it this far off the line (mm):', [mm for mm, ok in seen.items() if ok])
assert not any(ok for mm, ok in seen.items() if abs(mm) <= 70) and seen[-90] and seen[90]
print('hidden_tag self-check OK')

# A wall blocks it too: red crate 1/2 of the competition picture, 0.12 m behind the long wall
import tempfile
import warehouse
from fake_mbot_core import World
d = tempfile.mkdtemp()
warehouse.write(d)
boxes = fake_camera.load_boxes(d + '/boxes.yaml')
(x, y), world = warehouse.m(warehouse.RED[2][0]), World(d + '/world.yaml')
for walls, want in ((world, False), (Open(), True)):
    ids = [t[0] for t in fake_camera.visible_tags(boxes, walls, x - 0.5, y, 0.0)]
    assert (1 in ids) == want, (want, ids)
print('wall blocks the view OK')
