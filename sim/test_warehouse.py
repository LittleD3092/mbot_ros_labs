"""Self-check for warehouse.py's read_survey (no ROS running): python3 sim/test_warehouse.py"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import warehouse as arena
from mbot_competition.warehouse import read_survey

P = [[dict(zip('xy', arena.m(c[0]))) for c in L] for L in (arena.GREEN, arena.RED)]
with tempfile.TemporaryDirectory() as d:
    for seed in range(20):
        arena.survey(d, seed)
        crates, problems = read_survey(d + '/tags.yaml', *P)
        assert not problems, problems
        for color, L in (('green', arena.GREEN), ('red', arena.RED)):
            for c, yaw, i in L:      # same IDs on both colours: told apart by place; odd side's direction kept
                x, y, out = crates[color][i]
                assert math.dist((x, y), arena.m(c)) < 0.08
                assert abs(math.remainder(out - math.radians(yaw), 2 * math.pi)) < math.radians(15)
    # Only the even side seen: the odd side's direction still follows (either of the two opposite ones)
    open(d + '/tags.yaml', 'w').write('tags:\n- {id: 6, x: %.3f, y: %.3f, yaw: %.3f}\n' % (*arena.m(arena.GREEN[2][0]), -math.pi / 2))
    crates, problems = read_survey(d + '/tags.yaml', *P)
    assert abs(math.sin(crates['green'][5][2])) < 1e-3 and len(problems) == 1, (crates, problems)
    # A box far from every crate in the config is reported, not used
    open(d + '/tags.yaml', 'w').write('tags:\n- {id: 1, x: 5.0, y: 5.0, yaw: 0.0}\n')
    crates, problems = read_survey(d + '/tags.yaml', *P)
    assert not crates['green'] and not crates['red'] and 'not near' in problems[0]
print('warehouse survey self-check OK')
