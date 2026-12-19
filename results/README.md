# Results and evidence

[← Main README](../README.md) · [Competition videos](COMPETITION_VIDEOS.md) · [New MuJoCo runs](simulations/README.md)

## Scored competition — Team 12

**Original recorded score: 1,000 / 1,200 points (83.3%)**. Later Event 2 outcome is reported separately and is not rescored.

| Event | Score | Max | Team 12 results |
| --- | ---: | ---: | --- |
| Event 1 — accuracy and speed | **300** | 300 | Completed map and return pose; speed **35.9 s**; 200 accuracy + 100 speed points. |
| Event 2 — factory patrol | **300** | 500 | Level 3: completed map and return pose, four tags in order, recovery completed after some tries; completed path in later physical tests (team report). |
| Event 3 — warehouse | **400** | 400 | **Four crates stacked, automatic control**; first try. |
| Total | **1,000** | **1,200** | Place/rank not supplied. |

Source: the Team 12 row and scoring column definitions supplied by the user; original row recorded two ordered tags and recovery flag 0. The later team-reported four-tag / recovery completion updates the narrative, not the original points, because no new score was provided. [Structured score row](competition-score.csv) · [Updated results recap (MP4)](results-walkthrough.mp4). Blank fields (including warehouse pushed-together and overall place) are intentionally preserved as blank, not 0. The rubric is described in the [ROB550 competition rules](https://rob550-docs.github.io/docs/botlab/checkpoints/competition.html). This score row supersedes the earlier pre-competition results in the original source package, including the former one-crate physical test.

### Competition demonstrations

[Complete playlist](https://youtube.com/playlist?list=PLVaDC46q73qk&si=HM5rCcHni9xN4Y95) · [Index of all ten individual videos](COMPETITION_VIDEOS.md)

| Event | Primary physical demonstration | Visualization |
| --- | --- | --- |
| 1 | [Accuracy](https://www.youtube.com/watch?v=elYZNdMHU1U) · [Speed](https://www.youtube.com/watch?v=tHXxyX-b00Q) | [Accuracy RViz](https://www.youtube.com/watch?v=gLNHjk_BOl8) |
| 2 | [Level 1](https://www.youtube.com/watch?v=Y84ehgit9Pg) · [Level 3 attempt](https://www.youtube.com/watch?v=ZEvIlXlosBc) | [Exploration](https://www.youtube.com/watch?v=sS0fgooiV-w) · [Recovery attempt](https://www.youtube.com/watch?v=xW1OnudoXTU) |
| 3 | [Warehouse mission](https://www.youtube.com/watch?v=_a90-Vvi1bE) | [Exploration](https://www.youtube.com/watch?v=EA6TkXObEWE) · [Mission RViz](https://www.youtube.com/watch?v=0LZFxPjOlGg) |

### Actual Event 2 map

| Physical run visualization (team supplied) | Actual Level 1 saved occupancy map used for MuJoCo geometry |
| --- | --- |
| ![Event 2 actual Foxglove occupancy and path](event2.webp) | [![Original real Level 1 PGM cropped for preview](event2-reference-map.png)](event2-reference-full.png) |

[Original Event 2 PGM](../software/mbot_ros_labs/sim/worlds/event2.pgm) · [YAML](../software/mbot_ros_labs/sim/worlds/event2.yaml). The screenshot is retained as physical evidence and is not claimed to be the same layout as the Level 1 saved grid.

## New offline MuJoCo physics runs

All four recordings use actual MuJoCo 3.3.7 dynamics in the supplied arenas. These separate offline experiments validate the requested simulator behaviors with idealized feedback; they do not execute the original ROS mission nodes or SLAM. [Detailed results, limitations and reproduction](simulations/README.md).

| Event | Measured model test | Recording |
| --- | --- | --- |
| 1 — Speed | 8 segments, 8 turns: **6.38 s** route, 0.11 cm return error; enhanced simulation drive profile | [MP4](simulations/event1-speed/event1-speed-mujoco.mp4) |
| 1 — Mapping | **29.58 s** route, 165 lidar scans, 0.70 cm return error | [MP4](simulations/event1-mapping/event1-mapping-mujoco.mp4) |
| 2 | Map using 850 scans, recover after random placement (seed 12), camera verify tags **1, 3, 5, 7** in order, return 1.79 cm from start | [MP4](simulations/event2/event2-mujoco.mp4) |
| 3 | **All four matching green/red pairs** lifted, transported and stacked; final height difference 118 mm and XY offsets 0.29–0.40 cm; actual Custom48h12 marker textures | [MP4](simulations/event3/event3-mujoco.mp4) |

![MuJoCo-generated map preview with actual trajectories](maps-preview.png)

The first two occupancy maps were built by integrating simulated lidar scans; the Event 3 panel is the reference warehouse arena overlaid with the measured run trajectory. Map colors distinguish free space, observed obstacles and unknown space.

## Earlier practice outcomes (original source README; not final scoring)

![Event 1 historical practice time tradeoff](event1-speed.png)

| Environment / settings | Time | Earlier reported behavior |
| --- | ---: | --- |
| Physical, 0.2 m/s / 0.79 rad/s | 52.7 s | End error not given |
| Physical, 0.3 m/s / 1.2 rad/s | 40.4 s | 0.5 cm end error; ~1 cm past corners |
| Physical, 0.4 m/s / 1.6 rad/s | 36–37 s | 3–5 cm end error, weaving, ~7 cm corner overshoot; nearly hit wall |
| Simulation, 11 trials (accuracy) | 49–59 s | 11/11 within 0.9–2.4 cm and <3° from start |

Earlier simulator mapping plus ordered patrol took about 250 s, ending 2 cm from start; recovery then patrol 108–124 s across six random starts. Earlier physical crate pick/stack succeeded once; the final scoring row now establishes four fully automatic stacks.

[Historical metrics (CSV)](reported-results.csv) · [Original package README](../software/mbot_ros_labs/mbot_competition/README.md)

## Saved map artifacts

![Three original supplied ROS occupancy grid maps](source-maps-preview.png)

| Map | Raw data |
| --- | --- |
| competition_map | [PGM](../software/mbot_ros_labs/mbot_nav/maps/competition_map.pgm) · [YAML](../software/mbot_ros_labs/mbot_nav/maps/competition_map.yaml) |
| final_map | [PGM](../software/mbot_ros_labs/mbot_nav/maps/final_map.pgm) · [YAML](../software/mbot_ros_labs/mbot_nav/maps/final_map.yaml) |
| event3_warehouse_map | [PGM](../software/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map.pgm) · [YAML](../software/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map.yaml) |

The archive also contains [maze1](../software/mbot_ros_labs/mbot_rosbags/maze1) and [slam_test](../software/mbot_ros_labs/mbot_rosbags/slam_test) ROS bags, which are lab examples rather than final-event records. For reproducibility, keep event logs, map/pose measurements, autonomy modes, actual score sheets and raw live footage separate from simulator outputs.
