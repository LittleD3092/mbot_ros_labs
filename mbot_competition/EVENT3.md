# Event 3: how it runs

Two runs: explore before the timer starts, then the scored mission.

## 1. Set up once

- **Fork** (`config/forklift.yaml`): set `enable_hardware: true`, and check `counts_per_mm` once as
  described there. After that nothing needs calibrating when the rack has been off, but **the fork
  must be all the way down at every launch**: that position is taken as the bottom.
- **Which crates are green** (`event3:` in `config/competition.yaml`): rough centres in the map
  frame, within 0.60 m. They are read off the competition page's picture, from START facing the
  right of the picture. Check them against the real layout.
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

From START, facing the right of the picture. Saves `event3_warehouse_map` (.yaml, .pgm) and
`event3_warehouse_map_tags.yaml` (every crate's place and IDs) in `mbot_nav/maps`. Check that
the tags file has all 8 crates.

## 3. The mission

```bash
ros2 launch mbot_competition event3.launch.py                 # event3.place in competition.yaml
ros2 launch mbot_competition event3.launch.py place:=stack    # 100 points a pair
ros2 launch mbot_competition event3.launch.py place:=touch    # 50 points a pair
```

It finds its own start pose with the lidar, so it can start anywhere on the map. A crate that
can't be reached yet is left for later; one that fails is tried once more.

## In the simulator

`make sim-e3`, `make sim-e3 PLACE=stack`, or `make sim-e3 CRATE=2` for one pick-up. The log's
`SCORE` lines say what the crates really did. See `sim/README.md` for what is guessed.

Code: `warehouse.py` (the mission), `crate_dock.py` (lining up and picking up), `scan_filter.py`
(lidar without the robot's own crate), `forklift_controller.py` (the servo).
