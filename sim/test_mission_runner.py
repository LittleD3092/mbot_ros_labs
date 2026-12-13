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
print('mission_runner self-check OK')
