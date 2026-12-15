"""Self-check for crate_dock's room_behind (no ROS running): python3 sim/test_room_behind.py"""
import math

import numpy as np
from mbot_competition.crate_dock import REAR, room_behind

wall = np.linspace(-0.5, 0.5, 101)
assert abs(room_behind(np.full(101, -0.30), wall) - (0.30 - REAR)) < 1e-6         # square behind
assert room_behind(np.full(101, 0.30), wall) == math.inf                           # in front: no matter
assert room_behind(wall, np.full(101, 0.15)) == math.inf                           # beside the robot
assert room_behind(np.array([-0.2]), np.array([0.0])) == math.inf                  # one stray beam
print('room_behind self-check OK')
