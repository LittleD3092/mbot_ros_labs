# MBot Competition Package

This package provides autonomous mission functionality for the MBot competition using ROS 2 Jazzy.

Competition-specific mission logic, navigation, and SLAM are maintained in `mbot_ros_labs`. Hardware drivers and robot description packages are reused from `mbot_ws`.

## Implemented Features

- **Event 1:** Accuracy and speed route runner.
- **Event 2 Level 1:** Autonomous frontier exploration.
- **Event 2 Level 2:** Ordered AprilTag patrol using surveyed tag positions.
- **Event 2 Level 3:** Localization recovery using AprilTag observations.
- **AprilTag mapping:** `tag_mapper` records tag positions in the map frame.
- **Event 3:** Warehouse mission and forklift service adapter.

This is a source-integrated first release, not a claim of field-tested robot code. Competition-specific routes, surveyed tag positions, crate mappings, forklift geometry, and safe servo travel limits must be verified before use.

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
ros2 launch mbot_competition event1.launch.py mode:=event1_speed record:=false  # speed run (0.4 m/s, 1.6 rad/s)
ros2 launch mbot_competition event1.launch.py start_foxglove:=false  # without Foxglove
```

`record:=false` skips the bag recording (it costs CPU that SLAM and the controller need); leave
it out for practice runs you want to record (see Recorded runs).

The speed run only raises the controller's top speed (`speed_linear`) and turn rate
(`speed_angular`); the accuracy run keeps 0.2 m/s and 0.79 rad/s. On the robot (2026-12-11):

| Speed run | Lap time | End |
|---|---|---|
| 0.2 m/s, 0.79 rad/s (accuracy speeds) | 52.7 s | |
| 0.3 m/s, 1.2 rad/s | 40.4 s | |
| 0.4 m/s, 1.6 rad/s (default) | 37 s | 3–5 cm, weaves (S shape) on the straights |

At 0.4 the robot overshoots corners and weaves: it reacts to a turn command ~0.1 s late, and
SLAM's pose is a little older still. If 0.4 proves unreliable, fall back to 0.3 / 1.2.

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
For reuse by Event 2 or Event 3, the map must be available in:
```text
mbot_nav/maps/
```
The map YAML and its associated image file must both be present. The map name used in later launches is the filename without `.yaml`.

---

## 4. Event 2 — Exploration, Tag Patrol, and Localization Recovery

Event 2 supports three modes.

### Level 1: Frontier Exploration

```bash
ros2 launch mbot_competition event2.launch.py
```

This mode starts the competition exploration stack, including:

- `mbot_slam/slam_node`
- `mbot_nav/navigation_node`
- `mbot_nav/controller_node`
- `mbot_nav/exploration_node`

It uses live LiDAR and odometry. Ensure `/scan`, `/odom`, and the required robot transforms are available.

When `exploration_node` logs `Exploration complete` (back at the start), the launch saves the
map to `~/mbot_ros_labs/mbot_nav/maps/competition_map_e2.{yaml,pgm}`, overwriting the last one. Levels 2
and 3 load `competition_map_e2` by default (`map_name:=...` for another). After the first save, run
`colcon build` once so the new map is installed; with `--symlink-install`, later saves are picked
up without rebuilding. Event 1's `competition_map_e1` is not touched.

Every run is recorded to `~/mbot_ros_labs/mbot_rosbags/<mode>_<date>_<time>`, as in Event 1
(see Recorded runs there). Add `record:=false` for scored runs.

### Level 2: AprilTag Patrol

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_patrol \
  map_name:=competition_map_e2
```

Replace `competition_map_e2` with the saved map name, without the `.yaml` extension.

This mode starts map-based localization and navigation, along with the camera and AprilTag detector.

### Level 3: Localization Recovery

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_recovery \
  map_name:=competition_map_e2
```

This mode uses AprilTag observations to support localization recovery.

### AprilTag Configuration and Calibration

Before patrol or recovery:

1. Calibrate the camera.
2. Place the resulting `ost.yaml` file in:

   ```text
   mbot_competition/calibration/ost.yaml
   ```

3. Verify that `config/camera.yaml` references:

   ```yaml
   camera_info_url: "package://mbot_competition/calibration/ost.yaml"
   ```

4. Verify the camera optical frame and its transform relative to `base_footprint`.
5. Verify the AprilTag family, tag sizes, and IDs in:

   ```text
   mbot_competition/config/tags_custom48h12.yaml
   ```

6. Survey the competition tags and save their positions in:

   ```text
   mbot_competition/config/tag_positions.yaml
   ```

Do not run patrol or recovery until camera calibration and tag positions have been verified.

### Survey AprilTags

Run the tag mapper while mapping, with `/detections` and the required `map` to camera transform available:

```bash
ros2 run mbot_competition tag_mapper --ros-args \
  -p output_file:=$HOME/mbot_ros_labs/src/mbot_competition/config/tag_positions.yaml \
  -p target_ids:="[1,2,3,4,5,6,7,8,9,10]" \
  -p min_observations:=5
```

Observe each tag from multiple viewpoints. Press `Ctrl+C` when surveying is complete.

Inspect the generated file:

```bash
cat ~/mbot_ros_labs/src/mbot_competition/config/tag_positions.yaml
```

Verify the four patrol tag IDs, surveyed positions, and approach directions against the actual competition layout.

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
ros2 launch mbot_competition event3_mapping.launch.py
```

This launch starts:
- Robot hardware and LiDAR.
- SLAM and navigation.
- Autonomous frontier exploration.
- Foxglove bridge for visualization.

**2. Complete exploration**

Allow the robot to explore the warehouse and return to its starting position.

The exploration node should report that exploration is complete.

**3. Save the warehouse map**

The intended map output is:

```text
mbot_nav/maps/event3_warehouse_map.yaml
mbot_nav/maps/event3_warehouse_map.pgm
```

Verify that both files exist:

```bash
ls -lh ~/mbot_ros_labs/src/mbot_nav/maps/event3_warehouse_map.*
```

**4. Build the workspace**

After saving the map, rebuild the competition workspace so the map is available to installed launch files:

```bash
cd ~/mbot_ros_labs
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
colcon build --symlink-install
```

### Stage 2: Autonomous Warehouse Mission

Once the preliminary map has been saved and verified, prepare the warehouse mission.

**1. Configure the mission**

Before running, verify:

- The warehouse map exists in `mbot_nav/maps/`.
- Camera calibration is correct.
- AprilTag family, IDs, and physical sizes match the official competition tags.
- Crate identities and source/target positions are surveyed.
- Approach poses and forklift geometry are verified.
- Four crate pairs are configured in `competition.yaml`.

**2. Start the Event 3 warehouse mission**

Open a new terminal and source both workspaces:

```bash
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
source ~/mbot_ros_labs/install/setup.bash
```

Launch the warehouse mission using the saved map:

```bash
ros2 launch mbot_competition event3.launch.py \
  map_name:=event3_warehouse_map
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

**Important limitation:** Autonomous pick-and-stack execution requires verified crate identities, surveyed approach poses, and forklift geometry. The forklift service adapter alone is not a complete warehouse manipulation planner.

Preliminary mapping and the scored warehouse mission are separate runs. Do not start the scored mission until the map and all mission configurations have been verified. Test the complete operation in a controlled environment before competition use.

---

## 6. Forklift Controller

The forklift controller has hardware disabled by default.

Install and configure `mbot_servo_lib` using its own README before attempting hardware operation.

Only enable the hardware after verifying the mechanism, servo connection, mechanical limits, and clearances.

Start the controller with calibrated values:

```bash
ros2 run mbot_competition forklift_controller --ros-args \
  -p enable_hardware:=true \
  -p port:=/dev/ttyAMA0 \
  -p servo_id:=1 \
  -p lower_position:=CALIBRATED_LOWER_COUNT \
  -p lift_position:=CALIBRATED_LIFT_COUNT
```

Replace the calibration placeholders with verified servo positions.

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
