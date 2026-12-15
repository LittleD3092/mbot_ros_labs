# Fake MBot: test Checkpoint 3.2 on the laptop

`fake_mbot.py` stands in for the real robot and `mbot_bringup`. It drives a
simulated MBot around a saved maze map using `/cmd_vel`, and publishes the
same `/odom`, `/tf`, `/tf_static` and `/scan` as the real robot. The scan
matches the real one: 1080 rays at 10 Hz in `lidar_link`, with the lidar
mounted backwards (yaw = π). Your `slam_node`, `navigation_node`,
`controller_node` and `exploration_node` run unchanged.

## Quick start (from the host)

```bash
make sim-explore                 # final_map, RViz, full exploration stack
make sim-explore SIM_MAP=maze2   # another map from mbot_nav/maps
make sim-explore SIM_FORK=true   # with the forklift: it can hit walls (BUMP warnings)
make sim-e2l1                    # Event 2 Level 1: same as sim-explore (same nodes as event2.launch.py)
make sim-e2l2                    # Event 2 Level 2: Level 1 (saved to sim_runs/event2), then the patrol
make sim-e2l3                    # Event 2 Level 3: Level 1, then recovery from a random spot (START="x y theta")
make sim-e2l2 LAYOUT=7           # ... in random maze no. 7 (also for sim-e2l1 and sim-e2l3)
make sim-e3                      # Event 3 with physics: mapping run (saved to sim_runs/event3), then stacking (100 points a pair),
                                 # from a random pose in the red area (SEED=n: repeatable; START="x y theta")
make sim-e3 PLACE=touch          # ... pushed together instead (50); CRATE=0..3 only picks up that green one
make sim-e3 LAYOUT=7             # ... random crate positions and IDs no. 7, instead of the competition page's picture
make shell                       # another terminal in the same container
```

The sim container uses ROS domain 77, local-only discovery and no static
peer, so nothing in it can reach the real robot, even if it's on the network.

## One node per terminal (closer to the checkpoint instructions)

```bash
make sim                         # terminal 1: opens a shell in the sim container
python3 sim/fake_mbot.py         # (in terminal 1)

make shell                       # terminals 2..5, one command each
ros2 run mbot_slam slam_node
ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf
ros2 run mbot_nav controller_node --ros-args -p use_localization:=true
ros2 run mbot_nav exploration_node
ros2 run rviz2 rviz2 -d mbot_nav/rviz/path_planning.rviz
```

Start `exploration_node` last, after SLAM has published a first `/map`.
To test the planner by itself, skip it and set goals with RViz's 2D Goal Pose.

## Ground truth (sim only)

| Topic | What |
|---|---|
| `/sim/world_map` | the real maze, in SLAM's `map` frame |
| `/sim/true_path` | where the robot really went |
| `/sim/true_pose` | where the robot really is |

Add these in RViz. If SLAM is working, `/map` lines up with `/sim/world_map`.
If a `BUMP:` warning appears in the fake robot's log, the robot touched a
wall: the planner's clearance or the controller's tracking is too tight.

## Initial localization on random mazes (Event 2, Level 3)

```bash
make sim-initial-localization                          # 10 random mazes, summary at the end
make sim-initial-localization TRIALS=30 SEED=5         # more, and repeatable
make sim-initial-localization VIEW=1 SEED=5 TRIAL=3    # watch trial 3 of seed 5 in RViz
```

Each trial makes a new maze with `sim/random_maze.py`: a `world` map the fake
robot drives in, and a `saved` copy with SLAM-like errors (a few cm of bend,
thick and broken walls, specks). The robot starts at a random pose, and
`localization_node -p global_init:=true` must find it on the saved map with no
2D Pose Estimate. Results per trial: `OK`; `AMBIGUOUS` (no pose because the spot
looks the same as another place, e.g. in a symmetric maze: the right answer);
`LOOKALIKE`, `WRONG` or `TIMEOUT` (failures, see the script's docstring).
It uses its own container and ROS domain, so it can run alongside `make sim`.
Maps and logs: `sim_runs/initial_localization/<seed>/trial_<n>/`.

## Parameters (`-p name:=value`)

| Name | Default | |
|---|---|---|
| `map_yaml` | `mbot_nav/maps/maze1.yaml` | world to simulate |
| `start_x`, `start_y`, `start_theta` | `0, 0, 0` | start pose, in that map's frame |
| `robot_radius` | `0.10` | collision disc, m |
| `odom_v_noise`, `odom_w_noise` | `0.02`, `0.02` | relative odometry error |
| `gyro_bias` | `0.0` | gyro heading (gyrodometry): constant turn-rate offset, rad/s (1σ). Use with a small `odom_w_noise`, e.g. `odom_w_noise:=0.005 gyro_bias:=0.002` |
| `range_noise` | `0.01` | lidar noise, m (1σ) |
| `lidar_sweep` | `true` | each ray measured at its own time during the sweep, like the real lidar; `false` = instantaneous scans |
| `lidar_sweep_time` | `0.0814` | sweep duration, s (measured on the real robot) |
| `seed` | `-1` | fixed seed = repeatable run |
| `max_v`, `max_w` | `0.8`, `4.0` | velocity limits |
| `tags_yaml` | `''` | tag boxes and camera (below); empty = none |

## Tag boxes and camera (Event 2, Event 3)

```bash
python3 sim/fake_mbot.py --ros-args -p map_yaml:=sim/worlds/event2.yaml -p tags_yaml:=sim/worlds/event2_boxes.yaml
```

`sim/worlds/event2.yaml` is the real Event 2 arena (our Level 1 map); `event2_boxes.yaml` puts
four 10 cm tag boxes in it, each with two IDs on alternate sides (1/2/1/2, 3/4/3/4,
5/6/5/6, 7/8/7/8), like the competition boxes. The fake
robot then also publishes what the camera and `apriltag_ros` do on the robot: `/detections`
and the TF `camera -> tagCustom48h12:<id>` for each tag it can read, plus the static
`base_link -> camera` from the real URDF.

What it reads, as measured on the robot (`mbot_rosbags` tag_check, 2026-12-12): tags up to
1.0 m away, within the 59 deg field of view, turned at most 60 deg from facing the camera,
the whole tag in the image, and not behind a wall or another box. Noise: 3 mm, 1 deg.

The boxes (11.8 cm with the pallet) are below the lidar, so they're not in `/scan`, but
they stop the robot's body: `BUMP: robot (body) hit box 1/2`. Self-check:
`python3 sim/test_fake_camera.py`. Numbers and the boxes file format: `sim/fake_camera.py`.

## Physics (Event 3)

`make sim-e3` uses `physics_mbot.py`: the same fake robot, but MuJoCo moves the robot, fork and
crates, so a crate can be pushed, twisted, lifted, dropped or stacked. A window shows the arena
(`warehouse.py`, read off the competition page's picture). The log says what happened: `PICKED UP`,
`DROPPED`, `FELL OVER`, `STACKED on its match (100 points)`, and `SCORE` with the total so far.

**The crate's weight and the fork's force and speed are guesses**: measure
them and fix the constants at the top of `physics_mbot.py`. It doesn't model the robot tipping,
the rack and pinion's teeth, or the servo overheating. Checks: `test_crate_dock.py` (lining up),
`test_crate_pick.py` (picking up, with physics), `test_warehouse.py` (green or red),
`test_room_behind.py` (backing up towards a wall).

## Lidar sweep

The real lidar takes about 81 ms per sweep, so while the robot turns, each ray
is measured from a slightly different heading, and `slam_node` deskews for
that. The fake lidar does the same: every ray is cast from the true pose at
its own measurement time, in the real driver's order (`ranges[0]` last). With
instantaneous scans (`lidar_sweep:=false`), SLAM's deskew bends correct scans
during turns, its heading drifts by 10-20 degrees, and walls get mapped twice.

## What it doesn't model

Wheel slip on the real floor, the MBot's real motor response, and
anything that isn't in the saved map (people, chair legs). Boxes don't move when bumped
(the real ones are light and get pushed), and the camera has no motion blur or lighting. Passing in sim
means the logic works. It doesn't guarantee the tuning works on the real
robot.
