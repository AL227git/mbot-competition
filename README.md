# MBot | ROB550 Botlab Competition

Autonomous mobile robot for SLAM, route tracking, AprilTag patrol, global localization and warehouse crate handling. Raspberry Pi 5 · Raspberry Pi Pico (RP2040) · ROS 2 Jazzy · Ubuntu 24.04.

## Results — Team 12

**Recorded score: 1,000 / 1,200 points (83.3%)** — original supplied score row. Later Event 2 successes are reported below; no revised points or place were supplied.

| Challenge | Score | Competition outcome (including later tests) |
| --- | ---: | --- |
| **Event 1 — Accuracy & speed** | **300 / 300** | Completed map and return pose; **35.9 s** speed run; 200 accuracy + 100 speed points. |
| **Event 2 — Factory patrol** | **300 / 500** | Level 3: completed map and return pose, **four tags in order**, completed the path and recovered after some tries (later physical tests, reported by the team). |
| **Event 3 — Warehouse** | **400 / 400** | All four crates stacked automatically on the first try. |
| **Total** | **1,000 / 1,200** | Original score row; later Event 2 outcomes are not rescored. |

[Original score data (CSV)](results/competition-score.csv) · [Later physical outcomes](results/competition-outcomes.md) · [Updated results video](results/results-walkthrough.mp4) · [Playable video gallery](index.html) · [Detailed results](results/README.md) · [Competition rubric](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html)

[![Animated competition results recap](results/results-preview.gif)](results/results-walkthrough.mp4)

### Competition videos

[Watch all 10 competition demonstrations](https://youtube.com/playlist?list=PLVaDC46q73qk&si=HM5rCcHni9xN4Y95) · [Complete video index and durations](results/COMPETITION_VIDEOS.md)

| Event | Robot demonstrations | RViz recordings |
| --- | --- | --- |
| **1 — Accuracy & speed** | [Accuracy](https://www.youtube.com/watch?v=elYZNdMHU1U) · [Speed](https://www.youtube.com/watch?v=tHXxyX-b00Q) | [Accuracy RViz](https://www.youtube.com/watch?v=gLNHjk_BOl8) |
| **2 — Factory patrol** | [Level 1](https://www.youtube.com/watch?v=Y84ehgit9Pg) · [Level 3 attempt](https://www.youtube.com/watch?v=ZEvIlXlosBc) | [Exploration RViz](https://www.youtube.com/watch?v=sS0fgooiV-w) · [Recovery RViz](https://www.youtube.com/watch?v=xW1OnudoXTU) |
| **3 — Warehouse** | [Four-crate mission](https://www.youtube.com/watch?v=_a90-Vvi1bE) | [Exploration RViz](https://www.youtube.com/watch?v=EA6TkXObEWE) · [Mission RViz](https://www.youtube.com/watch?v=0LZFxPjOlGg) |

The playlist page and all ten titles were verified previously. Click any video or open the [playable demonstration gallery](index.html) for embedded players. The YouTube clips remain hosted by YouTube.

### Actual Event 2 map and trajectory

| Competition map screenshot (team-supplied) | Actual saved Event 2 reference map |
| --- | --- |
| [![Foxglove occupancy and trajectory screenshot](results/event2.webp)](results/event2.webp) | [![Original Level 1 occupancy map](results/event2-reference-map.png)](results/event2-reference-full.png) |

The left image is the actual team-provided Foxglove visualization; review the visible lab endpoint before public publication. The right image is the original real Level 1 occupancy map from the project, cropped and enlarged without redrawing. The MuJoCo Event 2 arena is built from that exact [PGM](software/mbot_ros_labs/sim/worlds/event2.pgm) and [YAML](software/mbot_ros_labs/sim/worlds/event2.yaml) (2 cm resolution). It is not a reconstruction of the later Level 3 screenshot. The [photo-derived arena generator](software/mbot_ros_labs/sim/event2_photo.py) is also retained from the original source.

### MuJoCo simulations — verified target runs

| Simulation | Measured result | Recording |
| --- | --- | --- |
| **Event 1 — speed** | **6.38 s** route (8.18 s with initialization/end hold); 8 segments and 8 turns; 0.11 cm return error; under 10 s. | [![Speed video](results/simulations/event1-speed/preview.gif)](results/simulations/event1-speed/event1-speed-mujoco.mp4) [MP4](results/simulations/event1-speed/event1-speed-mujoco.mp4) |
| **Event 1 — mapping** | **29.58 s** route (31.38 s with holds); 165 simulated lidar scans integrated; 0.70 cm return error. | [![Mapping video](results/simulations/event1-mapping/preview.gif)](results/simulations/event1-mapping/event1-mapping-mujoco.mp4) [MP4](results/simulations/event1-mapping/event1-mapping-mujoco.mp4) |
| **Event 2 — map, recover and patrol** | **348.20 s** total; 850 lidar scans, all four tags surveyed; random relocation (seed 12), lidar scan matching, camera-confirmed order **1 → 3 → 5 → 7**, returned within **1.79 cm** of start. | [![Patrol video](results/simulations/event2/preview.gif)](results/simulations/event2/event2-mujoco.mp4) [MP4](results/simulations/event2/event2-mujoco.mp4) |
| **Event 3 — warehouse** | **4/4 pairs stacked** on the matching red crates in one continuous **470.08 s** run; final offsets 0.29–0.40 cm; genuine Custom48h12 tag textures encode numeric IDs 1–8. | [![Warehouse video](results/simulations/event3/preview.gif)](results/simulations/event3/event3-mujoco.mp4) [MP4](results/simulations/event3/event3-mujoco.mp4) |

All four runs recorded zero wall-contact control samples. Accelerated animated previews above play in the README; click the MP4 links or open the [full video gallery with playback controls](index.html). The displayed arena uses dark navy walls against a light cream background; unknown map regions are blue-gray. 

![MuJoCo map preview: Event 1 and 2 lidar maps with measured paths and Event 3 warehouse reference arena with executed trajectory](results/maps-preview.png)

[Simulation details, occupancy grids and raw trajectories](results/simulations/README.md) · [Software simulation harness](software/simulation_recordings/README.md)

Actual **MuJoCo 3.3.7** dynamics and contacts on the supplied arenas, with a separate offline controller. The speed profile deliberately increases simulated drive limits (3.0 m/s, 16 rad/s maximum commands), not the real MBot's rating. Event 1/2 mapping integrates simulated lidar rays using ideal poses, and Event 2 uses a reference-map scout route before scan-to-map recovery and saved-map patrol with ideal relative odometry. Event 2 tags are geometric camera detections rather than image-decoded AprilTags. Event 3 uses ideal crate and robot pose feedback rather than image-decoded control; real Custom48h12 IDs 1–8 are printed on the crate surfaces, and the source marker images were independently decoded with zero Hamming errors. ROS 2/Docker were unavailable, so these are not full-stack ROS/SLAM executions or official scoring runs. The physical competition scores above are separate.

### Event 3 — AprilTag marker IDs

![Genuine Custom48h12 source images, independently decoded with corresponding numbers](software/simulation_recordings/apriltags/tag-reference.png)

Each matching crate pair uses the same odd/even IDs (1/2, 3/4, 5/6, 7/8). These patterns were generated using the AprilTag 3 library; [marker decode results](software/simulation_recordings/apriltags/verification.json). The mission controller still uses ideal poses. Independent spot checks of rendered frames decoded all eight IDs with zero Hamming errors at least once: [rendered-frame decode results](results/simulations/event3/rendered-tag-decode.json).

![Actual rendered warehouse frame with coded tag face visible](results/simulations/event3/apriltag-closeup.png)

## Demonstrations

| Hardware assembly | Software structure and setup |
| --- | --- |
| [![Forklift v7 assembly walkthrough](hardware/demos/hardware-preview.gif)](hardware/demos/hardware-assembly.mp4) | [![Software setup walkthrough](software/demos/software-preview.gif)](software/demos/software-setup.mp4) |
| [Watch the hardware video](hardware/demos/hardware-assembly.mp4) · [Assembly instructions](hardware/README.md) | [Watch the software video](software/demos/software-setup.mp4) · [Build and run instructions](software/README.md) |

These are captioned instructional walkthroughs based on the supplied CAD renders, actual engineering PDF drawings and code structure, not recordings of new robot runs.

<details>
<summary>Embedded full-length video players (HTML-capable Markdown viewers)</summary>

<video controls preload="metadata" width="100%" poster="results/simulations/event1-speed/thumbnail.png" src="results/simulations/event1-speed/event1-speed-mujoco.mp4"></video>
<video controls preload="metadata" width="100%" poster="results/simulations/event1-mapping/thumbnail.png" src="results/simulations/event1-mapping/event1-mapping-mujoco.mp4"></video>
<video controls preload="metadata" width="100%" poster="results/simulations/event2/thumbnail.png" src="results/simulations/event2/event2-mujoco.mp4"></video>
<video controls preload="metadata" width="100%" poster="results/simulations/event3/thumbnail.png" src="results/simulations/event3/event3-mujoco.mp4"></video>
<video controls preload="metadata" width="100%" poster="hardware/demos/hardware-cover.png" src="hardware/demos/hardware-assembly.mp4"></video>
<video controls preload="metadata" width="100%" poster="software/demos/software-cover.png" src="software/demos/software-setup.mp4"></video>
<video controls preload="metadata" width="100%" src="results/results-walkthrough.mp4"></video>

## Hardware drawings and CAD

| Component | Original CAD rendering (PNG) | Original dimensioned drawing (PNG preview) | Source files |
| --- | --- | --- | --- |
| Guide rail v7 | ![Guide rail CAD](hardware/Guide%20Rail.png) | [![Guide rail PDF drawing](hardware/drawings/guide-rail-v7-drawing.png)](hardware/Guide%20Rail%20v7.pdf) | [PDF](hardware/Guide%20Rail%20v7.pdf) · [PNG](hardware/drawings/guide-rail-v7-drawing.png) · [STL](hardware/Guide%20Rail%20v7.stl) |
| Pinion v7 | ![Pinion CAD](hardware/Pinion.png) | [![Pinion PDF drawing](hardware/drawings/pinion-v7-drawing.png)](hardware/Pinion%20v7.pdf) | [PDF](hardware/Pinion%20v7.pdf) · [PNG](hardware/drawings/pinion-v7-drawing.png) · [STL](hardware/Pinion%20v7.stl) |
| Rack and fork v7 | ![Rack CAD](hardware/Rack.png) | [![Rack PDF drawing](hardware/drawings/rack-v7-drawing.png)](hardware/Rack%20v7.pdf) | [PDF](hardware/Rack%20v7.pdf) · [PNG](hardware/drawings/rack-v7-drawing.png) · [STL](hardware/Rack%20v7.stl) |

The dimensioned PNGs are direct full-page 160 dpi rasterizations of the original team-created PDFs, click the drawing to open the PDF at full detail. [Hardware assembly guide](hardware/README.md).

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

Scoring, autonomy conditions and time limits are defined in the [official ROB550 rules](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html). The original supplied score was 1,000 out of the 1,200 rubric maximum. A revised score for the later successful Event 2 tests was not supplied.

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
