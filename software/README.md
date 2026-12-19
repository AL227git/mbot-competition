# Software integration • ROS 2 Jazzy

[← Overview and results](../README.md) · [Software setup video](demos/software-setup.mp4) · [Hardware](../hardware/README.md)

## Architecture

```mermaid
flowchart TD
  L[LiDAR /scan] --> SL[mbot_slam: occupancy grid + particle filter]
  O[Pico /odom and /tf] --> SL
  V[Camera + image_proc + AprilTag] --> T[tag_mapper /detections]
  SL -->|map + pose| N[mbot_nav: A* planner]
  T -->|map_nav + tag survey| N
  SL --> X[Frontier exploration]
  X -->|goals| N
  M[mission_runner] -->|goals / route| N
  M -->|Event 1 waypoints| PP[mbot_nav: pure pursuit]
  N -->|waypoints| PP
  PP -->|cmd_vel| P[Pico control / micro-ROS agent]
  T --> M
  M -->|warehouse / crate_dock| F[forklift_controller]
  F -->|UART| D[Dynamixel servo]
```

| Directory / package | Responsibility |
| --- | --- |
| [mbot_firmware_ros](mbot_firmware_ros) | Pico motor control, sensor readings, odometry, USB micro-ROS transport, calibration |
| [mbot_ros2_ws](mbot_ros2_ws) | Base/underlay ROS packages: bringup, URDF, interfaces, vision, optional Nav2; camera and LiDAR dependencies |
| [mbot_ros_labs/mbot_competition](mbot_ros_labs/mbot_competition) | Launch files, event orchestration, tag mapping, docking, warehouse and forklift |
| [mbot_ros_labs/mbot_nav](mbot_ros_labs/mbot_nav) | A* path planning, pure pursuit controller, frontier exploration, map files |
| [mbot_ros_labs/mbot_slam](mbot_ros_labs/mbot_slam) | Mapping, deskewed scans, particle-filter SLAM and localization |
| [mbot_servo_lib](mbot_servo_lib) | Dynamixel X-series/XL320 Python wrappers |
| [mbot_ros_labs/forklift](mbot_ros_labs/forklift) | Standalone servo jog and staged crate pick/stack |
| [mbot_ros_labs/sim](mbot_ros_labs/sim) | Fake robot and MuJoCo warehouse physics, Docker-based simulation and tests |
| [mbot_ros_labs/mbot_rosbags](mbot_ros_labs/mbot_rosbags) | Supplied maze1/slam_test MCAP bags and metadata |

## Prerequisites

- On the robot: Pi 5, course Ubuntu 24.04 image, ROS 2 Jazzy, micro-ROS agent, device aliases and firmware uploader from the [ROB550 system setup](https://rob550-docs.github.io/docs/botlab/mbot-system-setup-Pi5.html) (includes a firmware calibration video).
- Toolchain: Git, CMake, Pico SDK including its submodules, ARM cross-compiler, Python 3, pip, rosdep and colcon. Camera driver needs a compatible libcamera installation from the course image.
- ROS packages include `apriltag_ros` with the course tag family support, `apriltag_msgs`, `image_proc`, `nav2_map_server`, `nav2_lifecycle_manager`, `foxglove_bridge`, and dependencies in each package.xml.
- For the laptop simulator: Docker, Make, Linux display support if using RViz, and sufficient CPU/disk. No Pi or firmware required for simulated runs.

### Prepare dependencies and workspace paths

From the extracted **repository root**, run:

```bash
bash software/scripts/fetch_dependencies.sh
bash software/scripts/link_workspaces.sh
```

The source ZIPs contained empty Git submodule placeholders, not the dependency source or pinned Git commit IDs. The fetch script clones their listed upstream URLs (SLLIDAR, camera_ros, DynamixelSDK) when missing. Default branches may change; use course-tested revisions where available, and record checkout hashes. No source is fetched automatically by unzipping.

The link script creates `~/mbot_ws/src` pointing to this project's `software/mbot_ros2_ws` and `~/mbot_ros_labs` pointing to `software/mbot_ros_labs`. The existing launch files expect these paths for maps and recordings. It refuses to overwrite an existing workspace. If your robot already has workspaces, back them up and choose your integration manually; do not mix duplicate packages or overwrite calibration files.

### Base ROS workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/mbot_ws
# Initialize rosdep only once, if not initialized: sudo rosdep init
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
colcon build --symlink-install
source install/setup.bash
```

Check that `camera_ros`, `sllidar_ros2`, `mbot_interfaces`, `mbot_description` and `mbot_vision` build. The supplied `mbot_vision/calibration` is empty except for its placeholder. The competition package contains a reference [ost.yaml](mbot_ros_labs/mbot_competition/calibration/ost.yaml), but the vision launch points to `package://mbot_vision/calibration/ost.yaml`. Calibrate the actual camera using the [vision guide](mbot_ros2_ws/mbot_vision/README.md#camera-calibration) and install the valid file at `~/mbot_ws/src/mbot_vision/calibration/ost.yaml`. Only use the provided reference file if it is verified for your camera. Rebuild the underlay after installing calibration.

### Competition workspace (overlay)

```bash
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
cd ~/mbot_ros_labs
rosdep install -y --from-paths mbot_competition mbot_nav mbot_slam --ignore-src --rosdistro jazzy
colcon build --symlink-install --packages-up-to mbot_competition
source install/setup.bash
```

Use a fresh shell for each physical run and source in this order:

```bash
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
source ~/mbot_ros_labs/install/setup.bash
```

Do not build every repository as a single colcon workspace: the firmware is a Pico CMake project, the servo library is a separate Python project, and the labs Docker context includes a second copy of interfaces intended only for container builds.

### Firmware

From the repo root, with the course-provided SDK and cross-compiler installed and `PICO_SDK_PATH` pointing to the SDK:

```bash
cmake -S software/mbot_firmware_ros -B software/mbot_firmware_ros/build
cmake --build software/mbot_firmware_ros/build -j2
```

Follow the official calibration procedure with the robot in a clear area and stop if anything is unsafe. Firmware flashing is a deliberate hardware step, not performed by the setup scripts:

```bash
cd software/mbot_firmware_ros/build
sudo mbot-upload-firmware flash mbot_calibrate_classic.uf2
# Wait for calibration to finish before flashing normal operation:
sudo mbot-upload-firmware flash mbot_classic_ros.uf2
```

Verify the USB debug and micro-ROS channels, and check the course-installed micro-ROS agent/controller is running. See [firmware README](mbot_firmware_ros/README.md) and the [official system setup](https://rob550-docs.github.io/docs/botlab/mbot-system-setup-Pi5.html#flash-mbot-firmware).

### Servo library

Only needed for physical forklift operation. Follow the [hardware section](../hardware/README.md#electrical-integration) first. Configure `/boot/firmware/config.txt` with the Pi 5 UART overlay below, following the [official servo guide](https://rob550-docs.github.io/docs/botlab/how-to-guide/mbot-servo-lib-guide.html):

```ini
[pi5]
dtoverlay=uart0-pi5
```

Add the user to `dialout`, reboot and check `/dev/ttyAMA0`:

```bash
sudo usermod -a -G dialout "$USER"
sudo reboot
# after reboot, in a robot terminal:
ls -l /dev/ttyAMA0
groups
```

After running the dependency helper, from the repository root install the following on the course robot image. These mirror the original library install script, but avoid its nested-submodule assumption now that the repo is consolidated:

```bash
sudo apt install python3-gpiozero
sudo python3 -m pip install --break-system-packages ./software/mbot_servo_lib/lib/DynamixelSDK/python
sudo python3 -m pip install --break-system-packages ./software/mbot_servo_lib
python3 -c 'from mbot_servo_library.xseries_wrapper import Servo; print("Servo library import OK")'
```

The course installer modifies the system Python environment; avoid this on an unrelated workstation. Keep `enable_hardware: false` in the competition forklift config until mechanical/servo checks are complete.

## Event execution

Before any autonomous operation, ensure the base control node is active, camera calibration is verified when needed, the area is clear, and the emergency stop is accessible. Event launch files bring up sensors themselves; do not launch duplicate LiDAR or TF publishers.

```bash
ros2 node list
ros2 topic list
ros2 topic hz /odom
# after the LiDAR has been brought up:
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
```

Only one node should own each transform edge, especially map → odom. For detailed arguments run `ros2 launch mbot_competition <launch-file> --show-args`.

### Event 1 — Route accuracy and speed

```bash
ros2 launch mbot_competition event1.launch.py
# stop the previous launch before launching the alternative:
ros2 launch mbot_competition event1.launch.py mode:=event1_speed
```

Verify `event1.route.movements` in [competition.yaml](mbot_ros_labs/mbot_competition/config/competition.yaml). It starts autonomously after an initialization delay. For scored runs, the project suggests `record:=false` to reduce CPU usage; leave recording enabled for practice evidence.

### Event 2 — Factory patrol

```bash
ros2 launch mbot_competition event2.launch.py
# wait for mapping, return and save; stop launch before next level:
ros2 launch mbot_competition event2.launch.py mode:=event2_patrol
# instructor relocates robot, stop prior launch before recovery:
ros2 launch mbot_competition event2.launch.py mode:=event2_recovery
```

Verify map and tag survey were saved. Use identical tag-width and wall/box settings across stages. Validate every tag before patrol. Consult [the competition README](mbot_ros_labs/mbot_competition/README.md#4-event-2--exploration-tag-patrol-and-localization-recovery).

### Event 3 — Warehouse

Use [Event 3 instructions](mbot_ros_labs/mbot_competition/EVENT3.md) and [hardware calibration](../hardware/README.md#unloaded-fit-and-calibration). For actual runs verify configuration, saved map and all eight crate positions. The map file in this archive does not include a fresh companion crate survey; mapping must generate it.

```bash
# preliminary mapping (rack removed if necessary):
ros2 launch mbot_competition event3_explore.launch.py
# after exploration and map/tag save, stop the launch:
ros2 run mbot_competition check_survey
# only after checks and rack reinstall, fully down:
ros2 launch mbot_competition event3.launch.py place:=stack
```

Never run an uncalibrated forklift. The original `event3_mapping.launch.py` contains legacy /home/mbot paths; use the current `event3_explore.launch.py` sequence above.

## Simulation and evidence

```bash
cd software/mbot_ros_labs
make sim-e2l1
make sim-e2l2
make sim-e2l3
make sim-e3
```

Use these targets separately on the host, not on the live robot. The supplied simulation [README](mbot_ros_labs/sim/README.md) explains seed/layout variation, collision warnings, topics and limitations. Before using network-connected non-simulation Makefile targets, replace the original `MBOT_IP` with your own robot's address.

Offline ROS bag analysis is supported with the supplied [maze1 and slam_test recordings](mbot_ros_labs/mbot_rosbags). Keep physical motor control disconnected and use a separate ROS domain for playback. The supplied bags are lab recordings, not independently authenticated competition runs.

See [results](../results/README.md) for reported measurements and limitations. This archive was assembled and statically checked; no ROS build or physical test was run in the packaging environment.

Additional course video: [Pico calibration routine on YouTube](https://www.youtube.com/watch?v=iIghZzf8ZQY) (embedded in the official system setup page; playback not independently verified).

## Recorded MuJoCo tests (added)

[Re-run the standalone physics recording harness](simulation_recordings/README.md) · [New simulator results/MP4s](../results/simulations/README.md). The recordings use the MuJoCo version and physics model in the supplied project; because ROS 2/Docker were absent, they are separate offline model tests with idealized feedback, lidar occupancy mapping and scan registration, rather than full ROS/SLAM mission executions. The speed profile deliberately alters simulation drive limits; it is not a live-robot recommendation. The physical competition score and ten original video links are documented separately in the [results guide](../results/README.md).
