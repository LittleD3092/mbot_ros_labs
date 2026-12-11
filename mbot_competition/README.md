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

Event 1 uses the competition mission runner. Accuracy mode starts the competition SLAM node and saves a map when the mission finishes. Speed mode runs the route without starting SLAM.

### Accuracy Run

```bash
ros2 launch mbot_competition event1.launch.py
```

### Speed Run

```bash
ros2 launch mbot_competition event1.launch.py mode:=event1_speed
```

### Run Without Foxglove

```bash
ros2 launch mbot_competition event1.launch.py start_foxglove:=false
```

### Configure the Route

Edit:

```text
mbot_competition/config/competition.yaml
```

Verify the route, speed, and mission parameters before running.

### Map Output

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

### Level 2: AprilTag Patrol

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_patrol \
  map_name:=competition_map
```

Replace `competition_map` with the saved map name, without the `.yaml` extension.

This mode starts map-based localization and navigation, along with the camera and AprilTag detector.

### Level 3: Localization Recovery

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_recovery \
  map_name:=competition_map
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

Launch the warehouse mission:

```bash
ros2 launch mbot_competition event3.launch.py
```

This launch starts the hardware, map-based localization/navigation, camera, and AprilTag detector required by the warehouse mission.

Before running:

- Ensure the requested map exists in `mbot_nav/maps/`.
- Verify camera calibration and AprilTag configuration.
- Verify crate identities and source/target positions.
- Verify approach poses and forklift geometry.

**Important limitation:** Autonomous pick-and-stack execution requires verified crate identities, approach poses, and forklift geometry. The forklift service adapter alone is not a complete warehouse manipulation planner.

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
