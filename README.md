# MBot | ROB550 Botlab Competition

Autonomous mobile robot for SLAM, route tracking, AprilTag patrol, global localization and warehouse crate handling. Raspberry Pi 5 · Raspberry Pi Pico (RP2040) · ROS 2 Jazzy · Ubuntu 24.04.

## Results — Team 12

**1,000 / 1,200 points (83.3%)**

| Challenge | Score | Competition outcome (supplied score row) |
| --- | ---: | --- |
| **Event 1 — Accuracy & speed** | **300 / 300** | Excellent map and return pose; **35.9 s** speed run; 200 accuracy + 100 speed points. |
| **Event 2 — Factory patrol** | **300 / 500** | Level 3 attempt; Good map, Excellent return pose, two tags in order, recovery not completed. No RViz goals, teleop or slam_toolbox assistance recorded. |
| **Event 3 — Warehouse** | **400 / 400** | All four crates stacked automatically on the first try. |
| **Total** | **1,000 / 1,200** | First-try score row; overall place not supplied. |

[Score data (CSV)](results/competition-score.csv) · [Updated results video](results/results-walkthrough.mp4) · [Detailed results](results/README.md) · [Competition rubric](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html)

### Competition videos

[Watch all 10 competition demonstrations](https://youtube.com/playlist?list=PLVaDC46q73qk&si=HM5rCcHni9xN4Y95) · [Complete video index and durations](results/COMPETITION_VIDEOS.md)

| Event | Robot demonstrations | RViz recordings |
| --- | --- | --- |
| **1 — Accuracy & speed** | [Accuracy](https://www.youtube.com/watch?v=elYZNdMHU1U) · [Speed](https://www.youtube.com/watch?v=tHXxyX-b00Q) | [Accuracy RViz](https://www.youtube.com/watch?v=gLNHjk_BOl8) |
| **2 — Factory patrol** | [Level 1](https://www.youtube.com/watch?v=Y84ehgit9Pg) · [Level 3 attempt](https://www.youtube.com/watch?v=ZEvIlXlosBc) | [Exploration RViz](https://www.youtube.com/watch?v=sS0fgooiV-w) · [Recovery RViz](https://www.youtube.com/watch?v=xW1OnudoXTU) |
| **3 — Warehouse** | [Four-crate mission](https://www.youtube.com/watch?v=_a90-Vvi1bE) | [Exploration RViz](https://www.youtube.com/watch?v=EA6TkXObEWE) · [Mission RViz](https://www.youtube.com/watch?v=0LZFxPjOlGg) |

The playlist page and all ten titles were verified. These are links to the original YouTube-hosted videos, not embedded local copies.

<details>
<summary>Event 2 Foxglove map and trajectory screenshot</summary>

![Event 2 Foxglove screenshot](results/event2.webp)

User-supplied screenshot, separate from the new simulator recordings. The screenshot contains the lab endpoint; review before public publication.
</details>

### MuJoCo simulations — verified target runs

| Simulation | Measured result | Recording |
| --- | --- | --- |
| **Event 1 — speed** | **6.38 s** route (8.18 s with initialization/end hold); 8 segments and 8 turns; 0.11 cm return error; under 10 s. | [![Speed video](results/simulations/event1-speed/thumbnail.png)](results/simulations/event1-speed/event1-speed-mujoco.mp4) [MP4](results/simulations/event1-speed/event1-speed-mujoco.mp4) |
| **Event 1 — mapping** | **29.58 s** route (31.38 s with holds); 165 simulated lidar scans integrated; 0.70 cm return error. | [![Mapping video](results/simulations/event1-mapping/thumbnail.png)](results/simulations/event1-mapping/event1-mapping-mujoco.mp4) [MP4](results/simulations/event1-mapping/event1-mapping-mujoco.mp4) |
| **Event 2 — map, recover and patrol** | **348.20 s** total; 850 lidar scans, all four tags surveyed; random relocation (seed 12), lidar scan matching, camera-confirmed order **1 → 3 → 5 → 7**, returned within **1.79 cm** of start. | [![Patrol video](results/simulations/event2/thumbnail.png)](results/simulations/event2/event2-mujoco.mp4) [MP4](results/simulations/event2/event2-mujoco.mp4) |
| **Event 3 — warehouse** | **4/4 pairs stacked** on the matching red crates in one continuous **470.08 s** run; final offsets 0.29–0.40 cm. | [![Warehouse video](results/simulations/event3/thumbnail.png)](results/simulations/event3/event3-mujoco.mp4) [MP4](results/simulations/event3/event3-mujoco.mp4) |

All four runs recorded zero wall-contact control samples. The displayed arena uses dark navy walls against a light cream background; unknown map regions are blue-gray. 

![MuJoCo map preview: Event 1 and 2 lidar maps with measured paths and Event 3 warehouse reference arena with executed trajectory](results/maps-preview.png)

[Simulation details, occupancy grids and raw trajectories](results/simulations/README.md) · [Software simulation harness](software/simulation_recordings/README.md)

Actual **MuJoCo 3.3.7** dynamics and contacts on the supplied arenas, with a separate offline controller. The speed profile deliberately increases simulated drive limits (3.0 m/s, 16 rad/s maximum commands), not the real MBot's rating. Event 1/2 mapping integrates simulated lidar rays using ideal poses, and Event 2 uses a reference-map scout route before scan-to-map recovery and saved-map patrol with ideal relative odometry. Event 2 tags are geometric camera detections rather than image-decoded AprilTags. Event 3 uses ideal crate and robot pose feedback. ROS 2/Docker were unavailable, so these are not full-stack ROS/SLAM executions or official scoring runs. The physical competition scores above are separate.

## Demonstrations

| Hardware assembly | Software structure and setup |
| --- | --- |
| [![Forklift v7 assembly walkthrough](hardware/demos/hardware-cover.png)](hardware/demos/hardware-assembly.mp4) | [![Software setup walkthrough](software/demos/software-cover.png)](software/demos/software-setup.mp4) |
| [Watch the hardware video](hardware/demos/hardware-assembly.mp4) · [Assembly instructions](hardware/README.md) | [Watch the software video](software/demos/software-setup.mp4) · [Build and run instructions](software/README.md) |

These downloadable MP4s are captioned instructional walkthroughs created from the supplied CAD renders, code structure and reported results, not recordings of new robot runs. GitHub may require downloading the MP4s to play them. Additional official video demonstrations are linked in the hardware and software guides.

## Hardware and software

<details>
<summary>Repository layout</summary>

```text
mbot-competition/
├── README.md
├── results/                     # Team 12 score, video index, map, MuJoCo MP4 and logs
├── hardware/
│   ├── README.md                # Parts, assembly, wiring, calibration
│   ├── *.stl / *.pdf / *.png     # Forklift v7 part files, drawings, CAD renderings
│   ├── Original_MBot.iam       # Inventor assembly
│   └── demos/                   # Hardware video + thumbnail
└── software/
    ├── README.md                # Architecture, setup, events, debugging
    ├── scripts/                 # Dependency and workspace helpers
    ├── simulation_recordings/  # Offline MuJoCo harness / reproduction
    ├── demos/
    ├── mbot_firmware_ros/       # RP2040 motor/encoder/IMU, USB micro-ROS
    ├── mbot_ros2_ws/            # Pi ROS drivers, description and interfaces
    ├── mbot_servo_lib/          # Dynamixel control over Pi UART
    └── mbot_ros_labs/           # Competition, SLAM, navigation, simulation, bags
```
</details>

### Quick start

1. Review the [competition rules](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html) and [hardware assembly guide](hardware/README.md). Do not power an unprepared robot.
2. Prepare the MBot Pi 5 system image and firmware using the [software guide](software/README.md).
3. Retrieve three upstream dependencies missing from the exported ZIPs; build the hardware ROS workspace before the competition workspace.
4. Verify odometry, LiDAR, TF, camera calibration and safe forklift limits before a run.
5. For the recorded offline tests, follow the [MuJoCo recording harness](software/simulation_recordings/README.md); for original ROS simulation, see the [simulator and Docker guide](software/mbot_ros_labs/sim/README.md).

### Competition coverage

| Event | Approach | Course maximum |
| --- | --- | ---: |
| 1 | Pure pursuit route following with SLAM; separate accuracy and speed settings | 300 |
| 2 | Frontier exploration, tag surveying, ordered patrol, particle-filter recovery | 500 |
| 3 | Pre-map warehouse, recognize matching crate pairs, align, lift, relocate and stack | 400 |

Scoring, autonomy conditions and time limits are defined in the [official ROB550 rules](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html). The team’s supplied scored total is 1,000 out of the 1,200 rubric maximum.

## Source and publication notes

This repository consolidates all five submitted archives. The original project source files, license notices, CAD data, ROS bags and configuration files are retained. The added documentation, walkthroughs and separate offline simulation harness explain their integration without changing the original competition algorithms. See [source inventory and verification](SOURCE_NOTES.md).

Before publishing publicly, review upstream code redistribution permissions, any course-specific restrictions, team/robot identifiers, the lab endpoint in the Foxglove screenshot, configured IPs and recorded data. No repository-wide license is inferred for files that did not supply one.

### Publish to GitHub

Extract the ZIP first, enter the `mbot-competition` directory, review the source and publication notes, then initialize your local Git repository:

```bash
git init -b main
git add .
git commit -m "Consolidate MBot competition hardware and software"
```

Create an empty GitHub repository under your own account, add its URL as `origin`, and push `main`. Use a private repository first if redistribution or recorded-data permissions are uncertain. The ZIP does not contain a configured GitHub remote.
