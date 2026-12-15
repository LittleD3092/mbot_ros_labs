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

# Event 3: each ID on two crates. The robot at (1.5, 0), facing up, sees a tag 0.5 m ahead; turned by
# 180 deg about (0.85, 0.93) the lidar fits as well
import math
import rclpy.clock
import rclpy.time
from geometry_msgs.msg import Pose, TransformStamped
from mbot_competition.mission_runner import quaternion_from_yaw


def pose(x, y, yaw):
    p = Pose()
    p.position.x, p.position.y, p.orientation = x, y, quaternion_from_yaw(yaw)
    return p


def lookup(_base, frame, _time):
    if not frame.endswith(':5'):
        raise TransformException('not in view')
    t = TransformStamped()
    t.header.stamp, t.transform.translation.x = rclpy.clock.ROSClock().now().to_msg(), 0.5
    return t


from tf2_ros import TransformException   # noqa: E402
right, mirrored = pose(1.5, 0.0, math.pi / 2), pose(0.2, 1.86, -math.pi / 2)
me = SimpleNamespace(candidates=[mirrored, right], base_frame='b', tf_buffer=SimpleNamespace(lookup_transform=lookup),
                     get_clock=rclpy.clock.ROSClock)
pick = lambda *t: CompetitionMission._pick_by_tag(me, [dict(id=i, x=x, y=y) for i, x, y in t])   # noqa: E731
assert pick((5, 0.1, 0.5), (5, 1.5, 0.55), (7, 0.2, 1.4)) is right          # green 5 elsewhere, red 5 ahead
assert pick((5, 1.5, 0.55), (5, 0.1, 0.5)) is right                         # in any order
assert pick((5, 0.2, 1.36), (5, 1.5, 0.5)) is None                          # the other 5 at the mirrored spot: look on
assert pick((7, 1.5, 0.5)) is None                                          # not the tag in view
print('mission_runner self-check OK')
