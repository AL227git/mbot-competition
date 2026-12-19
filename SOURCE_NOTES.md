# Source inventory and packaging notes

The five user-supplied archives were unpacked into one flat GitHub-ready project (not linked to a remote):

| Input archive | Destination |
| --- | --- |
| hardware.zip | hardware/ |
| mbot_firmware_ros-main.zip | software/mbot_firmware_ros/ |
| mbot_ros2_ws-main.zip | software/mbot_ros2_ws/ |
| mbot_ros_labs-main(1).zip | software/mbot_ros_labs/ |
| mbot_servo_lib-main.zip | software/mbot_servo_lib/ |

Each original file is retained, including the firmware's precompiled micro-ROS library, original notices, source README files, CAD assembly and drawings, map images, simulation files and two MCAP recordings. No original algorithm was modified. Original nested .gitmodules files are retained as dependency provenance; these ZIP snapshots do not contain gitlinks or dependency commits. Use the added dependency fetch helper and your course-tested revisions before building.

Added: root README, hardware/software setup guides, results summary and CSV, map and time-comparison previews, three captioned MP4 walkthroughs, two workspace scripts, a repository-level ignore file, Team 12 score CSV, the supplied Event 2 Foxglove screenshot, the ten-video index, and new offline MuJoCo recordings with source, trajectory CSVs, JSON summaries, observed maps and tag centers.

The original documents mention an older source snapshot, and some legacy paths/configurations do not match the current competition launches; use the newly documented workspace layout and launch sequence. Camera calibration, crate survey and actual robot hardware checks are required before live operation. The user subsequently supplied a score row and playlist link; all ten video titles and durations are verified and indexed in results/COMPETITION_VIDEOS.md. The video files remain hosted on YouTube. The CAD and software setup MP4s are instructional walkthroughs, whereas the new MuJoCo MP4s record real offline physics runs. The supplied score row supersedes older competition-status descriptions in the source READMEs, which remain unchanged.

**Public GitHub review:** original files retain their attribution, team/robot names, configured lab IP address, calibration data and recorded ROS bags. Review their redistribution/privacy implications and course rules before creating a public repository. There is no new blanket license. Nested firmware license and package declarations remain intact.

## Verification

See `VERIFICATION.txt` for static checks. ROS 2 and Pico SDK were not installed in the packaging environment, and no robot or motor controller was attached. The new isolated MuJoCo harness has run and rendered four model tests; it does not run ROS 2, SLAM, firmware or live hardware. See results/simulations/README.md.

Update: original score row retained; team-reported later Event 2 tests completed the ordered patrol and recovery. Added original real Level 1 map preview, actual PDF rasterizations and genuine Custom48h12 marker textures with source-image decode checks, playback gallery and embedded animated previews.
