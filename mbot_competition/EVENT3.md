# Event 3: how it runs

Two runs: explore before the timer starts, then the scored mission.

## 1. Set up once

- **Fork** (`config/forklift.yaml`): for another fork than the v7 one, check `counts_per_mm` once as
  described there. After that nothing needs calibrating when the rack has been off, but **the fork
  must be all the way down at every launch**: that position is taken as the bottom.
- **Which crates are green** (`event3.red_from_x` in `config/competition.yaml`): both colours carry the
  same IDs, so the side decides: left of the middle wall is green (the corridor too), right of it red.
  The wall is found in the saved map, near that line. The line is in the map frame, so **start the mapping run at START, facing the right of the competition page's picture**.
  Nothing else about the layout has to be filled in.
- **Pallet**: slots 32 x 12 mm, so a prong (28 mm) has 2 mm on each side. The line-up limits are at
  the top of `crate_dock.py`.

Try the pieces one at a time, with a crate ~0.4 m ahead and nothing else driving:

```bash
ros2 launch mbot_competition hardware.launch.py        # terminal 1
ros2 launch mbot_competition vision.launch.py          # terminal 2
ros2 run mbot_competition crate_dock --ros-args -p tag_id:=1 -p stop:=0.25   # only line up
ros2 run mbot_competition forklift_controller --ros-args --params-file mbot_competition/config/forklift.yaml
ros2 run mbot_competition crate_dock --ros-args -p tag_id:=1 -p pick:=true   # line up and pick up
```

## 2. Explore (before the timer)

```bash
ros2 launch mbot_competition event3_explore.launch.py
```

**Take the rack off first**: mapping doesn't need it, and when the robot turns in the rooms the fork
catches on posts and crates (in the simulator it got stuck). Put it back, all the way down, before
the mission.

The robot first looks into the three green rooms from fixed spots in the corridor (`event3.look_first`
in `config/competition.yaml`: check them against the real layout). Then it looks at the floor, then
along the walls, until it has seen all 8 crates, and drives back. A spot with a crate on it is dropped.
With the rack off, the robot also gets past a crate in the middle of the corridor.

From START, facing the right of the picture. Saves `event3_warehouse_map` (.yaml, .pgm) and
`event3_warehouse_map_tags.yaml` (every crate's place and IDs) in `mbot_nav/maps`. Check that
the tags file has all 8 crates, and that the robot didn't move any: if it did, map again.
`ros2 run mbot_competition check_survey` checks that every crate was found, and only once: on `MAP AGAIN`,
map again. No `colcon build` is needed before the mission: it loads these files by their path.

## 3. The mission

```bash
ros2 launch mbot_competition event3.launch.py                 # event3.place in competition.yaml
ros2 launch mbot_competition event3.launch.py place:=stack    # 100 points a pair
ros2 launch mbot_competition event3.launch.py place:=touch    # 50 points a pair
```

It finds its own start pose, so it can start anywhere on the map. The arena looks nearly the same turned
by 180°: where the lidar fits several places, it turns on the spot until it sees a crate's tag, which picks
one. Leave room to turn. A crate that
can't be reached yet is left for later; one that fails is tried once more.

Both runs are recorded in `~/mbot_ros_labs/mbot_rosbags/`: the mapping run as `event2_explore_<date>`, the
mission as `event3_<date>`, with every node's messages.

## In the simulator

`make sim-e3`, `make sim-e3 PLACE=touch`, or `make sim-e3 CRATE=2` for one pick-up. The log's
`SCORE` lines say what the crates really did. See `sim/README.md` for what is guessed.

Code: `warehouse.py` (the mission), `crate_dock.py` (lining up and picking up), `scan_filter.py`
(lidar without the robot's own crate), `forklift_controller.py` (the servo).
