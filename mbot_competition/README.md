# MBot Competition Package

This package provides autonomous mission functionality for the MBot competition using ROS 2 Jazzy.

The package includes mission launch files and supporting nodes for Event 1, Event 2, and Event 3.

## Implemented Features

- **Event 1:** Accuracy and speed route runner.
- **Event 2 Level 1:** Autonomous frontier exploration.
- **Event 2 Level 2:** Ordered AprilTag patrol using surveyed tag positions.
- **Event 2 Level 3:** Localization recovery using AprilTag observations.
- **AprilTag mapping:** `tag_mapper` records tag positions in the map frame.
- **Event 3:** Forklift service adapter with hardware disabled by default.

## Important Limits and Required Calibration

This is a source-integrated first release, not a claim of field-tested robot code.

The original source archive did not contain all competition-specific calibration information, including surveyed tag positions, crate source/target mappings, forklift geometry, and safe servo travel limits.

Before competition:

1. Configure the Event 1 route in `config/competition.yaml`.
2. Run `tag_mapper` during mapping to create `config/tag_positions.yaml`.
3. Verify the four patrol tag IDs and their approach directions.
4. Verify the following live topics and transforms:
   - `map -> base_footprint`
   - `base_footprint -> camera optical frame`
   - `/detections`
   - `/odom`
   - `/cmd_vel`
5. Calibrate forklift lift and lower positions, both unloaded and loaded.
6. Verify mechanical travel limits and clearances before enabling forklift hardware.

**Event 3 limitation:** Autonomous pick-and-stack execution requires verified crate identities, approach poses, and forklift geometry. The forklift service adapter alone is not a complete warehouse manipulation planner.

---

## Build the Competition Package

Run these commands from the workspace root:

```bash
cd ~/mbot_ros_labs
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mbot_competition
source install/setup.bash
```

Build the package again whenever you modify its source code or configuration files.

## Source a New Terminal

Every time you open a new terminal, run:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/mbot_ros_labs
source install/setup.bash
```

Run these commands before launching competition nodes.

## Dependencies

The competition package expects the following dependencies from the existing workspace or ROS 2 installation:

- `nav2_msgs`
- `apriltag_msgs`
- `tf2_ros`
- `nav_msgs`
- `geometry_msgs`
- `std_srvs`
- `python3-yaml`
- `python3-numpy`

---

## Launch Prerequisites

Bring up the MBot and the required SLAM or localization/Nav2 components according to the selected event's requirements.

### Mapping and Exploration

```bash
ros2 launch mbot_bringup mbot_bringup.launch.py
```

Launch the appropriate SLAM or navigation components as required by the selected mission.

### Localization and Navigation with a Saved Map

```bash
ros2 launch mbot_bringup mbot_bringup.launch.py
ros2 launch mbot_navigation navigation_launch.py map_name:=YOUR_MAP
```

- Replace `YOUR_MAP` with the saved map name.
- Ensure the AMCL initial pose is established before navigation, or use Event 2 recovery mode after verifying the tag and camera extrinsics.

---

## Survey AprilTags

Run `tag_mapper` during mapping when `/detections` and the `map -> camera` transform are available.

```bash
ros2 run mbot_competition tag_mapper --ros-args \
  -p output_file:=$HOME/mbot_ros_labs/src/mbot_competition/config/tag_positions.yaml \
  -p target_ids:="[1,2,3,4,5,6,7,8,9,10]" \
  -p min_observations:=5
```

Move or drive the robot so each marker is observed from several viewpoints.

Press `Ctrl+C` when surveying is complete. The tag mapper saves the surveyed positions.

Verify the generated file:

```bash
cat ~/mbot_ros_labs/src/mbot_competition/config/tag_positions.yaml
```

---

# Competition Launch Commands

Before launching an event:

1. Open a VSCode terminal.
2. Source the ROS 2 and workspace environments.
3. Make sure the required robot, sensor, SLAM, or localization components are running as required by the event.
4. Launch the desired event.

## Event 1 — Accuracy and Speed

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

### Specify Another Map

Replace `my_map` with the desired map name. Do not include the file extension.

```bash
ros2 launch mbot_competition event1.launch.py map_name:=my_map
```

---

## Event 2 — Exploration, Tag Patrol, and Localization Recovery

### Exploration

```bash
ros2 launch mbot_competition event2.launch.py
```

### Tag Patrol

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_patrol \
  map_name:=competition_map
```

### Localization Recovery

```bash
ros2 launch mbot_competition event2.launch.py \
  mode:=event2_recovery \
  map_name:=competition_map
```

Replace `competition_map` with the desired saved map name.

---

## Event 3 — Warehouse Challenge

```bash
ros2 launch mbot_competition event3.launch.py
```

---

## Event 3 — Forklift Adapter

First install `mbot_servo_lib` using its own README.

The forklift controller has hardware disabled by default. Only enable it after verifying the physical mechanism, travel limits, and clearances.

Start the adapter with explicitly calibrated values:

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

Only call these services after confirming that the mechanism is clear.

Lift:

```bash
ros2 service call /forklift/lift std_srvs/srv/Trigger {}
```

Lower:

```bash
ros2 service call /forklift/lower std_srvs/srv/Trigger {}
```

---

## Source-Derived Interfaces

The following interfaces are used by the integrated packages:

- AprilTag launch in `mbot_vision` publishes detections on `/detections`.
- MBot firmware documents `/odom`, `/imu`, `/motor_vel`, `/encoders`, `/battery_adc`, and `/tf`.
- `mbot_navigation` uses Nav2 `NavigateToPose` on `/navigate_to_pose`.
- The robot base frame used by the exploration node is `base_footprint`.
- The servo library documents `mbot_servo_library.xseries_wrapper.Servo`, GPIO half-duplex UART, and `/dev/ttyAMA0` at 57600 baud.

---

## Safety Notes

- Keep the robot's operating area clear before starting autonomous missions.
- Keep an accessible emergency stop available.
- Test new routes at low speed in a controlled area before competition.
- Do not enable forklift hardware before verifying mechanical limits and safe clearances.
- Verify sensor topics, transforms, and localization before autonomous navigation.
- Stop the mission immediately if the robot behaves unexpectedly.