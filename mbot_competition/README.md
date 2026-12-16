# MBot Competition Package

This package provides autonomous mission functionality for the MBot competition using ROS 2 Jazzy.

Competition-specific mission logic, navigation, and SLAM are maintained in `mbot_ros_labs`. Hardware drivers and robot description packages are reused from `mbot_ws`.

## Demo Videos

Watch the complete demonstration of the MBot Competition Package:

[MBot Competition Demo Playlist](https://www.youtube.com/playlist?list=PLVaDC46q73qk)

## Implemented Features

- **Event 1:** Accuracy and speed route runner.
- **Event 2 Level 1:** Autonomous frontier exploration.
- **Event 2 Level 2:** Ordered AprilTag patrol using surveyed tag positions.
- **Event 2 Level 3:** Localization recovery by a lidar search of the saved map; AprilTags settle ties.
- **AprilTag mapping:** `tag_mapper` records tag positions in the map frame.
- **Event 3:** Warehouse mapping, the pick-and-stack mission, and the forklift controller.

Events 1 and 2 have been run on the robot. Event 3's full mission has only been run in the simulator; on the robot, picking up one crate and stacking it on another has worked once. Competition-specific routes, surveyed tag and crate positions, forklift geometry, and safe servo travel limits must be verified before use.

---

## 1. Workspace Setup

The project uses two workspaces:

- `~/mbot_ws`: Hardware drivers, robot description, camera and LiDAR packages, and shared interfaces.
- `~/mbot_ros_labs`: Competition missions, navigation, SLAM, and competition launch files.

Build the hardware workspace first:

```bash
cd ~/mbot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Then build the competition workspace:

```bash
cd ~/mbot_ros_labs
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
colcon build --symlink-install
```

Open a new terminal and source both workspaces in this order before running commands:

```bash
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
source ~/mbot_ros_labs/install/setup.bash
```

Do not source the workspaces in the reverse order.

### Dependencies

The competition package uses ROS 2 packages and hardware packages including:

- `mbot_nav`
- `mbot_slam`
- `mbot_interfaces`
- `sllidar_ros2`
- `mbot_description`
- `camera_ros`
- `image_proc`
- `apriltag_ros`
- `nav2_map_server`
- `nav2_lifecycle_manager`
- `apriltag_msgs`
- `tf2_ros`
- `nav_msgs`
- `geometry_msgs`
- `std_srvs`

These packages must be available in the sourced workspaces or ROS 2 installation.

---

## 2. Hardware and Sensor Launching

The competition launch files start the hardware components they need through the competition package's own `hardware.launch.py`.

For normal competition launches, do not separately launch `mbot_bringup` or another LiDAR driver. The hardware launch starts:

- Robot state publisher
- Joint state publisher
- SLLIDAR A1 driver

The existing MBot control node is expected to run independently and provide `/odom`, `/tf`, and motor control interfaces.

Before starting an event, verify:

```bash
ros2 node list
ros2 topic list
```

Check odometry:

```bash
ros2 topic info /odom -v
ros2 topic hz /odom
```

Check LiDAR:

```bash
ros2 topic info /scan -v
ros2 topic hz /scan
```

Expected interfaces include:

- `/odom` — `nav_msgs/msg/Odometry`
- `/scan` — `sensor_msgs/msg/LaserScan`
- `/cmd_vel` — velocity commands to the robot
- `/tf` — robot transforms

If `/scan` is missing, check the LiDAR serial connection and driver output before starting SLAM or exploration.

---

## 3. Event 1 — Accuracy and Speed

Both runs drive the route on the SLAM map: `slam_node` maps and gives the robot's pose, and
`controller_node` (pure pursuit) follows it. The mission runner turns the moves in
`config/competition.yaml` (`event1.route.movements`, the competition drawing: one lap that ends
at the start) into corner points from the start pose and sends them on `/waypoints`. The last
point is the start pose with the start heading, so the run ends there. No A* planner: the robot
drives the given lines. The cones are too short for the lidar and are not in the map; the route
passes ~0.43 m from them.

```bash
ros2 launch mbot_competition event1.launch.py record:=false                     # accuracy run (saves the map)
ros2 launch mbot_competition event1.launch.py mode:=event1_speed record:=false  # speed run (0.3 m/s, 1.2 rad/s)
ros2 launch mbot_competition event1.launch.py start_foxglove:=false  # without Foxglove
```

`record:=false` skips the bag recording (it costs CPU that SLAM and the controller need); leave
it out for practice runs you want to record (see Recorded runs).

The speed run only raises the controller's top speed (`speed_linear`) and turn rate
(`speed_angular`); the accuracy run keeps 0.2 m/s and 0.79 rad/s. On the robot (2026-12-11):

| Speed run | Lap time | End |
|---|---|---|
| 0.2 m/s, 0.79 rad/s (accuracy speeds) | 52.7 s | |
| 0.3 m/s, 1.2 rad/s (default) | 40.4 s | 0.5 cm, ~1 cm past the corners (2026-12-15) |
| 0.4 m/s, 1.6 rad/s | 36–37 s | 3–5 cm, weaves (S shape) on the straights, ~7 cm past the corners: nearly hit a wall |

At 0.4 the robot overshoots corners and weaves: it reacts to a turn command ~0.1 s late, and
SLAM's pose is a little older still.

The mission starts 8 s after launch, after the start pose is captured. Keep the robot still
until it moves. It logs `Event 1 route done: N s after it left the start` (close to how the
speed run is timed), then `Final pose error: dx, dy, dtheta`
(SLAM's own estimate, see below) and `MISSION COMPLETE`.

Simulator (fake MBot in the arena from the drawing, `sim/worlds/event1.yaml`): 11 of 11 runs
ended 0.9–2.4 cm and under 3° from the start, in 49–59 s.

### Configure the Route
Edit:
```text
mbot_competition/config/competition.yaml
```
Verify the route, speed, and mission parameters before running.

### Testing the accuracy run on the robot

1. **Place the robot on the start sheet** (circles of 3, 5, 10 and 20 cm, and a guiding line):
   the robot's centre on the circles' centre, facing along the guiding line (+x, the first leg).
2. **Run** the accuracy launch. Don't touch the robot until `MISSION COMPLETE` (the last line:
   the route is done and the robot has stopped; `MISSION INCOMPLETE` means a step failed).
3. **Read the error off the sheet:** the smallest circle the robot's centre is inside (3 cm is
   full points), and how far its heading is off the guiding line (15° for full points).
4. **Compare with the log's `Final pose error`**, which is where SLAM thinks the robot is:
   - log small, sheet large: SLAM's pose is off (map drift). Look at the map and the scan
     match, not the controller.
   - log large too: the controller stopped early (e.g. the wheels stuck in static friction
     near the goal). See `goal_threshold`, `heading_threshold`, `min_angular_speed` in
     `mbot_nav/include/controllers/pure_pursuit_controller.hpp`.
5. Repeat 3–5 times and note both errors and the time.

### Recorded runs

Every run is recorded to `~/mbot_ros_labs/mbot_rosbags/<mode>_<date>_<time>` (`/scan`, `/odom`,
`/tf`, `/tf_static`, `/imu`, `/cmd_vel`, `/waypoints`), until you Ctrl-C the launch. Stop it
soon after `MISSION COMPLETE`: a run is ~16 MB per minute. The folders are in `.gitignore`;
delete old ones now and then. `bag_dir:=<folder>` records elsewhere.

### Map Output

The accuracy run saves the map to `~/mbot_ros_labs/mbot_nav/maps/competition_map_e1.{yaml,pgm}`
(with `--free 0.196`, so unknown space doesn't load as free). Rebuild (`colcon build`) before
another launch uses it by name (`map_name:=competition_map_e1`).

The accuracy launch saves the generated map after the mission. Verify the configured save location in `event1.launch.py`.
Events 2 and 3 don't use this map (their mapping runs save their own).
The map YAML and its associated image file must both be present. The map name used in later launches is the filename without `.yaml`.

---

## 4. Event 2 — Exploration, Tag Patrol, and Localization Recovery

Event 2 supports three modes.

### Level 1: Frontier Exploration

```bash
ros2 launch mbot_competition event2.launch.py

# Boxes with two IDs each (1/2, 3/4, ...) instead of papers on the walls:
ros2 launch mbot_competition event2.launch.py tags_on_walls:=false
```

This mode starts the competition exploration stack, including:

- `mbot_slam/slam_node`
- `mbot_nav/navigation_node`
- `mbot_nav/controller_node`
- `mbot_nav/exploration_node`

It uses live LiDAR and odometry. Ensure `/scan`, `/odom`, and the required robot transforms are available.

Place the robot at the start before launching. The launch first resets odometry
(`/reset_odometry`), so the start is the map's (0, 0, 0), which Level 2 relies on. If it logs
`ODOMETRY NOT RESET`, stop and launch again.

When `exploration_node` logs `Exploration complete` (back at the start), the launch saves the
map to `~/mbot_ros_labs/mbot_nav/maps/competition_map_e2.{yaml,pgm}`, overwriting the last one. Levels 2
and 3 load that file directly by default, so no `colcon build` is needed in between
(`map_name:=...` for another: a path, or a name in mbot_nav/maps). Event 1's `competition_map_e1`
is not touched.

On competition day, three launches, one per level (Ctrl-C between them):

1. Level 1: `ros2 launch mbot_competition event2.launch.py`. Wait for `Exploration complete` and
   the map save, with the robot back at the start; tell the instructor.
2. Level 2: leave the robot where it is (the start) and run
   `ros2 launch mbot_competition event2.launch.py mode:=event2_patrol`.
3. Level 3: the instructor places the robot; run
   `ros2 launch mbot_competition event2.launch.py mode:=event2_recovery`.

Two options depend on what the tags are on that day; give them at **all three levels**:

- `tags_on_walls` (default `true`): tags can be papers on the walls or boxes with one side showing,
  with any IDs (0-42210). Every ID counts as one tag in one place, and the robot stops only on the side Level 1
  read it from. A tag with a wall of the map right at its face is a paper; any other goes into the
  planner's map as a 10 cm box. A box is only known once its tag has been read: from a side without
  a tag the robot can drive into it. `tags_on_walls:=false` is for boxes with two IDs each (1/2, 3/4, ...),
  each on two opposite sides: one stop per box, at whichever side is nearer.
- `tag_width` (default `0.09`): printed width of the whole tag pattern in metres (not the paper).
  Measure it: with another size every distance is wrong by the same factor.

Levels 2 and 3 use Level 1's map and tag survey, so Level 1 comes first in every attempt. In the
sim, `make sim-e2l2` and `make sim-e2l3` do the same (see sim/README.md).

The tag boxes are surveyed during the same run: `tag_mapper` (see Survey AprilTags) saves every
box the camera sees to `competition_map_e2_tags.yaml`, next to the map, which Levels 2 and 3
load by default. The boxes are below the lidar, so it also adds them to `/map_nav`, the map the
planner and explorer use; the saved map stays SLAM's own (localization only sees walls). A box
goes into `/map_nav` from its first detection, so the planner steers around it at once; the saved
file only lists boxes seen `min_observations` times (3).

The lidar finishes the map before the camera has seen every wall, so `wall_checker` marks the
wall cells and open-floor points (0.25 m or more from walls) the camera has seen and publishes
`/wall_viewpoints`: spots facing the ones it has not. With `tags_on_walls`, each side of a wall
counts by itself, and only once seen from at most 55 degrees off straight on. With the default Event 2 settings, after the frontiers
run out, `exploration_node` drives to those viewpoints (one it can't reach now is tried again later; one
it has waited 8 s at is dropped) and then returns to the start. Once `tag_mapper` has
confirmed tags in 4 places over 0.3 m apart (`tags_on_walls:=false`: all 4 ID pairs), the wall checks stop: the explorer
only finishes the frontiers. Its log says
`Walls checked by the camera: X of Y cells, floor X of Y points; N viewpoints left` every 10 s. The 10 minutes cover Level 1 and the
patrol together, so the explorer heads home after `explore_time` seconds (default 300) even
with viewpoints left: `explore_time:=240` leaves more for the patrol. In RViz, add a PoseArray
display on `/wall_viewpoints` (sim/sim_tags.rviz has one).
+ The shared exploration node also supports `survey_priority` (default `false`).
+ The competition launch forwards `floor_first` to this parameter, so standard
+ Event 2 exploration retains the behavior above. Runs with `floor_first:=true`,
+ including Event 3 preliminary mapping, enable interleaved floor surveying
+ and frontier exploration. See Stage 1 of Event 3 below.

`event2.launch.py` turns on two controller options. They are off by default in `mbot_nav`'s
exploration and navigation launches, so Event 1 doesn't use them (Event 3 does):

- `use_wall_map`: near walls the controller tracks the path with a short lookahead. Pure pursuit
  cut corners by 1-3 cm and clipped wall ends on paths at the planner's 11 cm fallback clearance.
- `stop_at_corners`: at corners sharper than 30 degrees the robot drives to the corner, turns on
  the spot, then goes on, so the camera sees the next stretch before the robot drives into it.

Every run is recorded to `~/mbot_ros_labs/mbot_rosbags/<mode>_<date>_<time>`, as in Event 1
(see Recorded runs there). Add `record:=false` for scored runs.

### Level 2: AprilTag Patrol

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_patrol

# Boxes with two IDs each (1/2, 3/4, ...) instead of papers on the walls:
ros2 launch mbot_competition event2.launch.py mode:=event2_patrol tags_on_walls:=false
```

It loads the map Level 1 just saved. Add `map_name:=<full path, without .yaml>` only for another
map; the tag boxes still come from Level 1's file (`tag_mapper` always loads that one).

This mode starts map-based localization and navigation, along with the camera and AprilTag detector.

Start it with the robot where Level 1 started: `mission_runner` gives localization that pose (the
saved map's origin), so no '2D Pose Estimate' is needed. It visits every tag Level 1
found (`tags_on_walls:=false`: one per box), in ascending ID order: 0.35 m from the box centre (`stop_distance_m`), facing the tag from up to 45
degrees off straight on (the nearest spot with room, at the face Level 1 saw most;
`tags_on_walls:=false`: or the opposite one), then a 360-degree turn. After the last tag it drives back to the start. In the sim (Event 2 world) Level 1 + Level 2 took
about 250 s and ended 2 cm from the start.

### Level 3: Localization Recovery

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_recovery

# Boxes with two IDs each (1/2, 3/4, ...) instead of papers on the walls:
ros2 launch mbot_competition event2.launch.py mode:=event2_recovery tags_on_walls:=false
```

This mode uses AprilTag observations to support localization recovery when the lidar alone can't decide.

The start pose is found by `localization_node`'s lidar search over the saved map (`global_init`).
Keep the robot still until it logs `Localized`. Where the room looks the same from two places
(e.g. turned 180 degrees), the search lists them on `/global_candidates` and waits; if the camera
sees a surveyed tag, `mission_runner` picks the place that puts the tag where Level 1 found its
box and sends it on `/initialpose`. With no tag in view it turns 45 degrees in place, stops and
looks again (controller_node publishes nothing until localized), and afterwards turns back to the
heading it was placed at. After a full circle without any tag it drives 0.3 m where the lidar is clear
and looks again from there. Then it runs the Level 2 patrol and returns to the mapping start (the saved map's origin, where Level 1 began), not to where it was placed. In the sim (Event 2 world, 6 random starts) the patrol
took 108-124 s.

### AprilTag Configuration and Calibration

Before patrol or recovery:

1. Calibrate the camera.
2. Place the resulting `ost.yaml` file in:

   ```text
   mbot_vision/calibration/ost.yaml
   ```

   (`mbot_vision` is in `~/mbot_ws`; rebuild that workspace if the file is new.)

3. Verify that `config/camera.yaml` references:

   ```yaml
   camera_info_url: "package://mbot_vision/calibration/ost.yaml"
   ```

4. Verify the camera optical frame and its transform relative to `base_footprint`.
5. Verify the AprilTag family, tag sizes, and IDs in:

   ```text
   mbot_competition/config/tags_custom48h12.yaml
   ```

6. Survey the competition tags. Event 2 Level 1 does this and saves their positions in:

   ```text
   ~/mbot_ros_labs/mbot_nav/maps/competition_map_e2_tags.yaml
   ```

Do not run patrol or recovery until camera calibration and tag positions have been verified.

### Survey AprilTags

Event 2 Level 1 does this by itself (see the end of this section). To survey by hand instead, not
during an Event 2 launch (it already runs `tag_mapper`), run the tag mapper while mapping, with `/detections` and the required `map` to camera transform available:

```bash
ros2 run mbot_competition tag_mapper --ros-args \
  -p output_file:=$HOME/mbot_ros_labs/mbot_nav/maps/competition_map_e2_tags.yaml \
  -p target_ids:="[1,2,3,4,5,6,7,8,9]" \
  -p min_observations:=5
```

Observe each tag from multiple viewpoints. Press `Ctrl+C` when surveying is complete.

Inspect the generated file:

```bash
cat ~/mbot_ros_labs/mbot_nav/maps/competition_map_e2_tags.yaml
```

Verify the four patrol tag IDs, surveyed positions, and approach directions against the actual competition layout.

`event2.launch.py` starts `tag_mapper` in every mode, so this happens automatically: Level 1
saves `~/mbot_ros_labs/mbot_nav/maps/competition_map_e2_tags.yaml`, and Levels 2 and 3 load it.
It reads each tag's pose from TF (`camera -> tagCustom48h12:<id>`; `/detections` has no pose),
puts the box centre 5 cm behind the tag, and groups IDs by box, so `x, y` in the file is the box
centre and `yaw` the heading the tag was seen from. It saves every second (no Ctrl-C needed)
and publishes `/map_nav` (the map plus the boxes) and `/tag_boxes` (markers for RViz).

---

## 5. Event 3 — Warehouse Challenge

Event 3 consists of two stages:

1. Preliminary warehouse mapping (before the scored challenge).
2. Autonomous warehouse pick-and-stack mission (during the scored challenge).

### Stage 1: Preliminary Warehouse Mapping

Before starting the scored warehouse challenge, map the warehouse area and save the map for reuse during Event 3.

This step can be performed before the competition timer starts.

**1. Start preliminary mapping**

```bash
ros2 launch mbot_competition event3_explore.launch.py

# Or set the goals yourself: click 2D Goal Pose in RViz (second command, another terminal), facing each crate.
# Once it has seen all 8 crates (or after 8 minutes) it drives back to START and saves the map by itself.
ros2 launch mbot_competition event3_explore.launch.py manual_goals:=true
ros2 run rviz2 rviz2 -d ~/mbot_ros_labs/mbot_nav/rviz/path_planning.rviz
```

Take the fork's rack off first, and start at START, facing the right of the competition page's picture.
Setting up, and stacking or touching: [EVENT3.md](EVENT3.md).

This launch starts:
- Robot hardware and LiDAR.
- SLAM and navigation.
- Camera and AprilTag detector, recording every crate's place and IDs.
- Autonomous exploration and priority floor-camera surveying, aiming to find all 8 crates
   while completing the map and respecting the existing exploration time limit.
- Foxglove bridge for visualization.
In another terminal with both workspaces sourced, verify the updated parameter:
```bash
ros2 param get /exploration_node survey_priority
```
Expected for Event 3: `Boolean value is: True`.
Standard Event 2 defaults should report `False`.

**2. Complete exploration**

Allow the robot to explore the warehouse and return to its starting position.

The exploration node should report that exploration is complete.

**3. Check the warehouse map**

The launch saves the map and the crates by itself when exploration is complete:

```text
mbot_nav/maps/event3_warehouse_map.yaml
mbot_nav/maps/event3_warehouse_map.pgm
mbot_nav/maps/event3_warehouse_map_tags.yaml
```

Verify that all three files are new, and that every crate was found exactly once. `MAP AGAIN` means crates
are missing, or the robot lost its place while mapping:

```bash
ls -lh ~/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map*
ros2 run mbot_competition check_survey
```

No `colcon build` is needed after saving these map files: the mission loads these files by their path.

### Stage 2: Autonomous Warehouse Mission

Once the preliminary map has been saved and verified, prepare the warehouse mission.

**1. Configure the mission**

Before running, verify:

- The warehouse map and its `_tags.yaml` exist in `mbot_nav/maps/`.
- Camera calibration is correct.
- AprilTag family, IDs, and physical sizes match the official competition tags.
- No crate has moved since the mapping run: the crates' places and IDs come from it.
- `event3.red_from_x` in `competition.yaml` separates the green crates (left) from the red ones (right).
- `event3.place` in `competition.yaml` is `stack` (100 points a pair) or `touch` (50).
- Before stacking, the robot sets the crate down and drives into it to push it back on the fork (about 15 s a crate).
  To skip that, add `reseat:=false` to the launch command below.
- The fork is set up (`config/forklift.yaml`, see [EVENT3.md](EVENT3.md)), and the rack is back on, all the way down.

**2. Start the Event 3 warehouse mission**

Open a new terminal and source both workspaces:

```bash
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
source ~/mbot_ros_labs/install/setup.bash
```

Launch the warehouse mission. It loads the map and crates saved in Stage 1; for others, give the map's
full path without `.yaml` (`map_name:=/full/path/name`), with `name_tags.yaml` next to it:

```bash
ros2 launch mbot_competition event3.launch.py
```

This launch starts the hardware, map-based localization and navigation, camera, AprilTag detector, and warehouse mission runner.

**3. Expected warehouse operation**

The mission is designed to:

- Locate the four green crates using their AprilTag IDs.
- Navigate to the forklift-accessible side of each crate.
- Lift each green crate.
- Navigate to its matching red destination crate.
- Lower and stack the crate.
- Repeat for all four crate pairs.

**Important limitation:** the full mission has only been run in the simulator so far. On the robot, picking up one crate and stacking it on another has worked once (2026-12-14).

Preliminary mapping and the scored warehouse mission are separate runs. Do not start the scored mission until the map and all mission configurations have been verified. Test the complete operation in a controlled environment before competition use.

---

## 6. Forklift Controller

The forklift controller's hardware is enabled in `config/forklift.yaml`, with the values measured on MBot `mbot-PM-team12-dianmouw` and its v7 fork. On another robot or fork, set `enable_hardware: false` until you have checked them.

Install and configure `mbot_servo_lib` using its own README before attempting hardware operation.

Only enable the hardware after verifying the mechanism, servo connection, mechanical limits, and clearances.

Heights are in mm above the bottom, in `config/forklift.yaml`. The bottom is wherever the fork is when
the controller starts, so **the fork must be all the way down**. For another fork,
check `counts_per_mm` once, as the file describes. `event3.launch.py` starts the controller by itself;
to try it alone:

```bash
ros2 run mbot_competition forklift_controller --ros-args \
  --params-file ~/mbot_ros_labs/mbot_competition/config/forklift.yaml
```

### Forklift Services

Lift:

```bash
ros2 service call /forklift/lift std_srvs/srv/Trigger {}
```

Lower:

```bash
ros2 service call /forklift/lower std_srvs/srv/Trigger {}
```

Only call these services when the mechanism and surrounding area are clear.

---

## 7. Important Interfaces and Transforms

Verify the following before autonomous operation:

| Interface | Purpose |
|---|---|
| `/odom` | Robot odometry |
| `/scan` | LiDAR scan |
| `/cmd_vel` | Robot velocity commands |
| `/detections` | AprilTag detections |
| `/tf` | Coordinate transforms |
| `/map` | Occupancy grid map |

Important transforms:

- `map → odom`
- `odom → base_footprint`
- `base_footprint → camera optical frame`
- `base_footprint → lidar_link`

Only one node should publish each TF edge. In particular, do not run the SLAM node and a separate localization node that both publish `map → odom` at the same time.

---

## 8. Safety and Competition Checklist

Before each physical run:

- Confirm the robot control node is running.
- Confirm `/odom` and `/scan` are publishing.
- Confirm required transforms are available.
- Confirm the correct map and mission configuration are loaded.
- Confirm camera calibration and tag positions for vision-based events.
- Test new routes at low speed in a controlled area.
- Keep the operating area clear.
- Keep an accessible emergency stop available.
- Verify forklift travel limits and clearances before enabling hardware.
- Stop the mission immediately if the robot behaves unexpectedly.
