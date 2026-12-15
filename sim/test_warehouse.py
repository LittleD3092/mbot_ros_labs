"""Self-check for warehouse.py's read_survey (no ROS running): python3 sim/test_warehouse.py"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import warehouse as arena
from mbot_competition.warehouse import read_survey

X = 0.55     # event3.red_from_x
with tempfile.TemporaryDirectory() as d:
    for seed in range(40):
        if seed >= 20:
            arena.shuffle(seed)
        arena.survey(d, seed)
        crates, problems = read_survey(d + '/tags.yaml', X)
        assert not problems, problems
        for color, L in (('green', arena.GREEN), ('red', arena.RED)):
            for c, yaw, i in L:      # same IDs on both colours: told apart by place; odd side's direction kept
                x, y, out = crates[color][i]
                assert math.dist((x, y), arena.m(c)) < 0.08
                assert abs(math.remainder(out - math.radians(yaw), 2 * math.pi)) < math.radians(15)
    # Only the even side seen: the odd side's direction still follows (either of the two opposite ones)
    open(d + '/tags.yaml', 'w').write('tags:\n- {id: 6, x: %.3f, y: %.3f, yaw: %.3f}\n' % (-0.13, 1.23, -math.pi / 2))
    crates, problems = read_survey(d + '/tags.yaml', X)
    assert abs(math.sin(crates['green'][5][2])) < 1e-3 and len(problems) == 1, (crates, problems)
    # Two crates with the same IDs on one side of the line: reported
    open(d + '/tags.yaml', 'w').write('tags:\n- {id: 1, x: 0.1, y: 1.0, yaw: 0.0}\n- {id: 1, x: 0.1, y: 2.0, yaw: 0.0}\n')
    assert 'two green' in read_survey(d + '/tags.yaml', X)[1][0]
print('warehouse survey self-check OK')

# After a pick-up: straight back until a turn with the crate clears the walls (layout 5 jammed on this post)
import numpy as np
from mbot_competition.warehouse import TURN_ROOM, turning_spot
post = np.meshgrid(np.arange(0.175, 0.305, 0.02), np.arange(0.871, 1.001, 0.02))
wx, wy = post[0].ravel(), post[1].ravel()
back = turning_spot(0.37, 1.17, math.pi, wx, wy, [])
assert 0.04 <= back <= 0.12 and np.hypot(wx - 0.37 - back, wy - 1.17).min() >= TURN_ROOM, back
assert turning_spot(0.60, 1.17, math.pi, wx, wy, []) == 0.0                        # room already: stay
assert turning_spot(0.37, 1.17, math.pi, wx, wy, [(0.57, 1.17, 0.0)]) < 0.02       # a crate right behind: stay
# In a corner after backing out (this scored 100 instead of 400): back in, to the nearest roomy spot
bx, by = np.array([0.29]), np.array([2.10])
back = turning_spot(0.31, 1.98, math.radians(-146), bx, by, [], forward=0.31)
px, py = 0.31 - back * math.cos(math.radians(-146)), 1.98 - back * math.sin(math.radians(-146))
assert -0.31 <= back < 0 and TURN_ROOM <= math.hypot(px - 0.29, py - 2.10) < TURN_ROOM + 0.03, back
assert turning_spot(0.31, 1.98, math.radians(-146), bx, by, []) >= 0.0                # without: never forward
# A crate too close to the only roomy spots for one carried low: not there
assert turning_spot(0.31, 1.98, math.radians(-146), bx, by, [(px, py, 0.0)], forward=0.31, beside=0.27) != back
print('turning spot self-check OK')

# The run-up to one crate past another (layout 29: crate 7 was turned 60 deg on the way to crate 3)
from mbot_competition.warehouse import near_way
assert near_way(0.37, 0.57, -0.03, 0.50, [(0.06, 0.62, 0.0)])            # beside the way: would be pushed
assert not near_way(0.37, 0.57, -0.03, 0.50, [(0.06, 0.70, 0.0)])        # further off: fine
assert not near_way(0.37, 0.57, -0.03, 0.50, [(-0.25, 0.48, 0.0)])       # behind the crate to pick up: fine
print('run-up self-check OK')

# The real arena, 2026-12-15: crate 7 beside the end of a wall. Coming from the west the robot hit that post
from mbot_competition.warehouse import tight
px, py = (g.ravel() for g in np.meshgrid(np.arange(1.33, 1.43, 0.02), np.arange(1.47, 1.58, 0.02)))
assert tight(1.497, 1.622, math.radians(172), 0.14, px, py)
assert not tight(1.497, 1.622, math.radians(82), 0.14, px, py)
print('run-up room self-check OK')

# The sim's random start: in the red area, off the boxes, and not always the same
for layout in range(8):
    if layout:
        arena.shuffle(layout)
    starts = [arena.red_start(s) for s in range(40)]
    assert len(set(starts)) == 40 and arena.red_start(3) == starts[3]
    assert all(x > 0.8 and math.dist((x, y), arena.m(c)) > 0.24 for x, y, _ in starts for c, _, _ in arena.GREEN + arena.RED)
print('red start self-check OK')
