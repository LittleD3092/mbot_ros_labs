"""Self-check for the forklift collision: python3 sim/test_fork_collision.py
The fork hits a wall 15 cm ahead, not when turned away, and blocks turning into it."""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_mbot_core import World, DiffDrive, FORK_POINTS
import tempfile; d = tempfile.mkdtemp()
img = np.full((100, 100), 254, np.uint8)          # 2 m x 2 m, origin (-1, -1), res 0.02
img[:, int((0.15 + 1) / 0.02)] = 0                # wall: vertical line at x = 0.15
open(f'{d}/w.pgm', 'wb').write(b'P5\n100 100\n255\n' + img.tobytes())
open(f'{d}/w.yaml', 'w').write('image: w.pgm\nresolution: 0.02\norigin: [-1, -1, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
w = World(f'{d}/w.yaml')
r = DiffDrive(0, 0, math.pi / 2, 1, 4, 10, 50, 0, 0, np.random.default_rng(0)); r.fork = True
assert not w.collides(0, 0, 0.10), 'body clear of a wall 15 cm away'
assert r.fork_hits(w, 0, 0, 0.0), 'fork tip (16.5 cm) hits the wall ahead'
assert not r.fork_hits(w, 0, 0, math.pi / 2), 'facing +y: clear'
r.set_cmd(0.0, -2.0)                              # turn right, toward the wall
for _ in range(200): r.step(0.01, w, 0.10)
assert r.bumped and r.bumped_part == 'fork', (r.bumped, r.bumped_part)
assert not r.fork_hits(w, r.x, r.y, r.theta) and math.degrees(r.theta) > 0, math.degrees(r.theta)
print('fork self-check OK; stopped turning at %.0f deg; %d fork points; farthest %.3f m'
      % (math.degrees(r.theta), len(FORK_POINTS), np.hypot(*FORK_POINTS.T).max()))
