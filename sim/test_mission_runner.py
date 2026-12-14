"""Self-check for mbot_competition's mission_runner tag stop checks (no robot or sim needed).

    source install/setup.bash && python3 sim/test_mission_runner.py

A stop must have room for the robot and a clear view of the tag: on arena 9 the robot once
stopped 45 deg off a tag with a wall corner between them.
"""
from types import SimpleNamespace

from mbot_competition.mission_runner import CompetitionMission

# 1 m x 1 m free map at 0.02 m, origin (0, 0); a wall stub x = 0.50, y 0.30..0.60
W = 50
data = [0] * (W * W)
for gy in range(15, 30):
    data[gy * W + 25] = 100
m = SimpleNamespace(data=data, info=SimpleNamespace(
    resolution=0.02, width=W, height=W, origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))))
me = SimpleNamespace(map_msg=m)
view = lambda *a: CompetitionMission._clear_view(me, *a)   # noqa: E731
room = lambda *a: CompetitionMission._room_at(me, *a)      # noqa: E731

assert view(0.2, 0.2, 0.8, 0.2)          # below the stub: clear
assert not view(0.2, 0.45, 0.8, 0.45)    # through the stub
assert not view(0.2, 0.2, 0.8, 0.7)      # diagonal across the stub
assert room(0.2, 0.2) and not room(0.45, 0.45) and not room(0.05, 0.5)   # wall; map edge

# The back of a box has its tag too; the back of a paper is the other side of the wall
me = SimpleNamespace(map_msg=m, stop_distance=0.35, tags_on_walls=False, _room_at=room, _clear_view=view,
                     _current_pose=lambda: dict(x=0.8, y=0.45))
paper = {'x': 0.55, 'y': 0.45, 'yaw': 0.0}    # on the stub's left side: read from the left
assert CompetitionMission._approach(me, paper)[0][0] > 0.6
me.tags_on_walls = True
assert all(x < 0.5 for x, _, _ in CompetitionMission._approach(me, paper))
print('mission_runner self-check OK')
