# Reproduce the recorded MuJoCo runs without ROS

This separate offline harness reuses the supplied MuJoCo model, arena world and tag geometry, Event 1 route configuration, and Event 3 warehouse generator. Original files are unchanged.

The harness runs real MuJoCo physics (2 ms step) but does not use the original ROS 2 mission nodes. It adds a lidar occupancy mapper, geometric camera tag survey, likelihood-field scan registration after relocation, saved-map A* patrol and four-pair forklift mission. Scout navigation and Event 1/3 feedback are idealized; post-recovery patrol uses ideal relative odometry. It is not full SLAM, image-based AprilTag detection or an official score. Event 1 speed uses modified simulation-only drivetrain limits.

## Run the four recordings

Linux Python 3.12, MuJoCo 3.3.7, ffmpeg, EGL/OpenGL support and the dependencies below. No robot connections or Docker are necessary.

From the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r software/simulation_recordings/requirements.txt
export MUJOCO_GL=egl
python software/simulation_recordings/advanced_runs.py all
python software/simulation_recordings/make_map_preview.py
```

Individual selectors: `event1-speed`, `event1-mapping`, `event1` (both), `event2`, `event3`. Use `--no-video` to write measurements without rendering; `--seed 12` selects the Event 2 randomized relocation (other seeds require validation). The original recorded driver entry point `record_simulations.py` delegates to the same CLI.

Outputs: each folder in `results/simulations/` includes summary JSON, measured trajectory CSV, thumbnail and H.264 MP4; the mapping missions also output PGM/YAML grids and color PNGs. Save terminal output as `run.log` if desired. `make_map_preview.py` builds the root README preview from the saved maps and actual trajectories. Event 3's panel uses the reference arena rather than claiming a lidar map. The four recordings use the actual solver clock; video playback may be faster than real time.

The Event 2 world uses the original real Level 1 `sim/worlds/event2.pgm` and its YAML unchanged. Event 2 and Event 3 crate faces use actual Custom48h12 tag textures. The eight source assets are checked into [apriltags/](apriltags); optional regeneration and independent clean-image ID decode: `pip install pupil-apriltags==1.0.4.post11` then `python software/simulation_recordings/generate_apriltags.py`. The mission still uses geometric camera / ideal pose feedback, not the AprilTag decoder. See [verification](apriltags/verification.json). To independently test actual H.264 frames, run `python software/simulation_recordings/verify_rendered_apriltags.py` with pupil-apriltags installed. The recorded frame spot check identified all eight IDs with zero Hamming distance at least once.

| Run | Configuration and measured route / mission time |
| --- | --- |
| Speed | Event 1, simulation-only 3 m/s and 16 rad/s drive profile; 6.38 s route |
| Mapping | Event 1, 0.34 m/s and 2.2 rad/s profile; 29.58 s route |
| Factory patrol | Blank lidar map initialized, original reference-map scout, randomized seed-12 relocation, scan-to-map recovery, mapped-tag patrol and return; 348.20 s |
| Warehouse | Original arena and crate layout, seeded red-area start, four consecutive verified physical stacks; 470.08 s |

The drive settings are simulation-only, not live-hardware recommendations. See [exact results and limitations](../../results/simulations/README.md).

## Full-stack reproduction (not executed in this session)

Use a development machine with Docker and display support. Follow the [original simulator README](../mbot_ros_labs/sim/README.md). The original project Docker image pins MuJoCo 3.3.7. For Event 2 and 3:

```bash
cd software/mbot_ros_labs
make sim-e2l1
# stop between runs
make sim-e2l2 FRESH=1
make sim-e2l3 FRESH=1 SEED=12
make sim-e3 FRESH=1 PLACE=stack SEED=12
```

For Event 1, the original route/world is described in the [competition package README](../mbot_ros_labs/mbot_competition/README.md) and the fake robot supports sim/worlds/event1.yaml. Simulate with the fake robot, SLAM, controller and mission_runner (not the hardware launch); source the built ROS workspaces. The manual recipe: build the original sim Docker workspace with make sim-build, start make sim, then open make shell terminals for the nodes below:

```bash
# terminal 1
python3 sim/fake_mbot.py --ros-args -p map_yaml:=sim/worlds/event1.yaml
# terminal 2
ros2 run mbot_slam slam_node --ros-args -p keep_walls:=0.4
# terminal 3
ros2 run mbot_nav controller_node --ros-args -p use_localization:=true -p linear_speed:=0.3 -p angular_speed_limit:=1.2
# terminal 4 (wait for valid map/pose first)
ros2 run mbot_competition mission_runner --ros-args -p mode:=event1_speed -p config:=/ws/mbot_competition/config/competition.yaml
# optional terminal 5
ros2 run rviz2 rviz2 -d mbot_nav/rviz/path_planning.rviz
```

This manual sequence is based on the original Event 1 launch and simulator source and was not executed here. To record an original full-stack run on Linux X11, start screen capture before launching the simulator, adjusting size to the display:

```bash
ffmpeg -f x11grab -framerate 24 -video_size 1920x1080 -i "$DISPLAY" \
  -c:v libx264 -preset veryfast -pix_fmt yuv420p event-fullstack.mp4
```

Stop capture with Ctrl-C after completion. Capture ROS logs using a terminal transcript or rosbag in the isolated simulator ROS_DOMAIN_ID (77); keep all physical robots disconnected. The supplied Make targets already isolate simulation DDS traffic from real robots.

[New simulation measurements](../../results/simulations/README.md)
