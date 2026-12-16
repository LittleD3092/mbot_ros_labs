"""Self-check for warehouse.py's read_survey (no ROS running): python3 sim/test_warehouse.py"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import warehouse as arena
import numpy as np
from mbot_competition.warehouse import read_survey

X = 0.85     # event3.red_from_x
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
    # The middle wall decides, also a leaning one; a green crate may stand in the corridor, beside it
    from mbot_competition.warehouse import middle_wall
    img = np.full((150, 150), 254, np.uint8)
    for r in range(20, 130):
        c = int((0.95 - 0.06 * (149.5 - r) * 0.02 + 0.5) / 0.02)
        img[r, c - 1:c + 2] = 0
    img[:, 50] = 0                                              # a longer wall, too far off
    open(d + '/a.pgm', 'wb').write(b'P5\n# CREATOR: map_saver\n150 150\n255\n' + img.tobytes())
    open(d + '/a.yaml', 'w').write('image: a.pgm\nresolution: 0.02\norigin: [-0.5, 0.0, 0]\n')
    wall, lean = middle_wall(d + '/a_tags.yaml', X)
    assert abs(wall - 0.95) < 0.03 and abs(wall + 2 * lean - 0.83) < 0.02, (wall, lean)
    assert middle_wall(d + '/nothing_tags.yaml', X) == (X, 0.0)
    open(d + '/a_tags.yaml', 'w').write('tags:\n- {id: 7, x: 0.76, y: 2.0, yaw: 0.0}\n- {id: 7, x: 0.90, y: 2.0, yaw: 0.0}\n')
    crates, problems = read_survey(d + '/a_tags.yaml', X)
    assert crates['green'][7][0] == 0.76 and crates['red'][7][0] == 0.90 and not problems, (crates, problems)
print('warehouse survey self-check OK')

# After a pick-up: straight back until a turn with the crate clears the walls (layout 5 jammed on this post)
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
from mbot_competition.warehouse import RUN_ROOM, safer_first, way_room
assert way_room(0.37, 0.57, -0.03, 0.50, [(0.06, 0.62, 0.0)]) < RUN_ROOM            # beside the way: would be pushed
assert way_room(0.37, 0.57, -0.03, 0.50, [(0.06, 0.70, 0.0)]) >= RUN_ROOM        # further off: fine
assert way_room(0.37, 0.57, -0.03, 0.50, [(-0.25, 0.48, 0.0)]) >= RUN_ROOM       # behind the crate to pick up: fine
print('run-up self-check OK')

# Robot, 2026-12-16: 1/2 went first and 3/4 beside it was hit. Only crates close together change the order
rooms = {(1, 3): 0.19, (3, 1): 0.38}
pick_first = lambda todo, near: safer_first(todo, lambda i, j: {i, j} in near, lambda i, j: rooms.get((i, j), 0.0))
assert pick_first([1, 5, 3, 7], [{1, 3}]) == 3 and pick_first([3, 1, 5, 7], [{1, 3}]) == 3
assert pick_first([1, 5, 3, 7], []) == 1 and pick_first([5, 1, 3, 7], [{1, 3}]) == 5
rooms = {(1, 3): 0.1, (3, 1): 0.2, (3, 5): 0.1, (5, 3): 0.2, (5, 1): 0.1, (1, 5): 0.2}      # each safer than the next: it must end
assert pick_first([1, 3, 5], [{1, 3}, {3, 5}, {1, 5}]) in (1, 3, 5)
print('pick order self-check OK')

# The real arena, 2026-12-15: crate 7 beside the end of a wall. Coming from the west the robot hit that post
from mbot_competition.warehouse import tight
px, py = (g.ravel() for g in np.meshgrid(np.arange(1.33, 1.43, 0.02), np.arange(1.47, 1.58, 0.02)))
assert tight(1.497, 1.622, math.radians(172), 0.14, px, py)
assert not tight(1.497, 1.622, math.radians(82), 0.14, px, py)
print('run-up room self-check OK')

# A way through a gap, and none once it's closed
from mbot_competition.warehouse import reachable
b = np.zeros((40, 40), bool)
b[:, 20] = True
b[10:13, 20] = False
assert reachable(b, (30, 5))[30, 35] and reachable(b, (30, 20))[30, 35]       # also from inside a wall's margin
b[:, 20] = True
assert not reachable(b, (30, 5))[30, 35] and reachable(b, (30, 5))[5, 5]
print('reach self-check OK')

# Carrying through a doorway: the usual room to the walls if there's a way, less if there isn't
from types import SimpleNamespace
from nav_msgs.msg import MapMetaData
from std_msgs.msg import Header
from mbot_competition.warehouse import CARRY_EXTRA, FORK_EXTRA, Warehouse


def carried_through(gap):
    """The room to the walls put() settles on, for a doorway of `gap` cells (2 cm) between robot and red crate."""
    cells = np.zeros((100, 100), np.int8)
    cells[:, 50], cells[40:40 + gap, 50] = 100, 0
    w = SimpleNamespace(
        walls=SimpleNamespace(header=Header(), data=cells.ravel(), info=MapMetaData(resolution=0.02, width=100, height=100)),
        obstacles={}, crates={'red': {1: (1.6, 1.0, 0.0)}}, place='stack', carrying=True, off_walls=None, off_stacks=None,
        m=SimpleNamespace(_current_pose=lambda: dict(x=0.4, y=1.0)), log=SimpleNamespace(error=lambda _: None),
        spots=lambda *_: [(1.4, 1.0, 0.0, 0.3, 0.0)], drive=lambda *_: False, put_down_here=lambda: None)
    w.publish_map = lambda: setattr(w.m, 'map_msg', Warehouse.grown_map(w))
    w.within_reach = lambda spots: Warehouse.within_reach(w, spots)
    Warehouse.put(w, 1, [])
    return w.off_walls


assert [carried_through(g) for g in (26, 19, 17)] == [CARRY_EXTRA, 0.06, FORK_EXTRA]
print('doorway self-check OK')

# Nothing but the time ends a run early: not a failed fork command, an error with one crate, or no room anywhere
def run_with(events):
    """The crates it tried, and whether all were placed. events: what happens to each try in turn, then 'ok'."""
    tried, forks = [], iter([False])
    w = Warehouse.__new__(Warehouse)

    def pick(odd, anyway):
        tried.append((odd, anyway))
        what = events.pop(0) if events else 'ok'
        if what == 'error':
            raise KeyError('a TF hiccup')
        return 'ok' if what == 'tight' and anyway else 'blocked' if what == 'tight' else what
    w.__dict__.update(
        problems=[], log=SimpleNamespace(**{k: (lambda *_: None) for k in ('info', 'warn', 'error')}), place='stack', carrying=False, walls=1,
        crates={'green': {1: (0, 0, 0), 3: (0, 1, 0)}, 'red': {1: (2, 0, 0), 3: (1, 0, 0)}}, obstacles={('green', 1): 0, ('green', 3): 0},
        m=SimpleNamespace(recover_localization=lambda: True, _capture_start=lambda: True, _spin_wait=lambda *_: True,
                          cmd_pub=SimpleNamespace(publish=lambda _: None)),
        fork=lambda _: next(forks, True), publish_map=lambda: None, next_up=lambda todo: todo[0], pick=pick,
        put=lambda odd, others: ('placed', (2, 0, 0)))
    return w.run(), tried


assert run_with([]) == (True, [(1, False), (3, False)])
assert run_with(['error', 'ok', 'failed']) == (True, [(1, False), (3, False), (1, False), (1, False)])
assert run_with(['tight'] * 3) == (True, [(1, False), (3, False), (1, True), (3, False)])
print('never give up self-check OK')

# The sim's random start: in the red area, off the boxes, and not always the same
for layout in range(8):
    if layout:
        arena.shuffle(layout)
    starts = [arena.red_start(s) for s in range(40)]
    assert len(set(starts)) == 40 and arena.red_start(3) == starts[3]
    assert all(x > 0.8 and math.dist((x, y), arena.m(c)) > 0.24 for x, y, _ in starts for c, _, _ in arena.GREEN + arena.RED)
print('red start self-check OK')
