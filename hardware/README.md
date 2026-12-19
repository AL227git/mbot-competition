# Hardware integration

[← Project overview and results](../README.md) · [Hardware assembly video](demos/hardware-assembly.mp4) · [Software setup](../software/README.md)

## Forklift v7

The attachment is a rack-and-pinion lift: the servo rotates the pinion, the vertical teeth on the rack translate that rotation into linear motion, and the guide rail constrains the rack. The fork prongs engage the pallet slots. The supplied CAD views show the assembled robot at its lower and upper positions.

| Lowered (start / approach) | Raised (stacking) |
| --- | --- |
| ![Lowered fork](Rack_down.png) | ![Raised fork](Rack_up.png) |

## Parts and fabrication

| Component | Original CAD rendering | Original engineering drawing | Files |
| --- | --- | --- | --- |
| Guide rail | ![Guide rail original CAD](Guide%20Rail.png) | [![Guide rail v7 drawing](drawings/guide-rail-v7-drawing.png)](Guide%20Rail%20v7.pdf) | [STL](Guide%20Rail%20v7.stl) · [PDF](Guide%20Rail%20v7.pdf) · [Drawing PNG](drawings/guide-rail-v7-drawing.png) |
| Pinion | ![Pinion original CAD](Pinion.png) | [![Pinion v7 drawing](drawings/pinion-v7-drawing.png)](Pinion%20v7.pdf) | [STL](Pinion%20v7.stl) · [PDF](Pinion%20v7.pdf) · [Drawing PNG](drawings/pinion-v7-drawing.png) |
| Rack and fork | ![Rack original CAD](Rack.png) | [![Rack v7 drawing](drawings/rack-v7-drawing.png)](Rack%20v7.pdf) | [STL](Rack%20v7.stl) · [PDF](Rack%20v7.pdf) · [Drawing PNG](drawings/rack-v7-drawing.png) |

The dimensioned drawing PNGs were rasterized at 160 dpi directly from the original PDFs. No dimensions have been fabricated or modified. Use the PDF for full-size dimensioning.

The original [Inventor assembly](Original_MBot.iam) is included. It may require externally referenced Inventor part files not present in the upload. The standalone STLs, drawings and images remain available. Use the drawing dimensions and verify print fit, gear tooth engagement and fasteners on the real robot. Print material, infill, tolerance and fastener sizes were not specified in the supplied archive, so confirm them rather than assuming a particular specification.

Other required hardware: MBot Classic chassis and control board, Raspberry Pi 5, Pico RP2040, camera, SLLIDAR A1, motor/encoder assemblies, power bank, compatible Dynamixel X-series servo (XL330 or XL430), course UART adapter, appropriate leads and mounting fasteners.

## Mechanical assembly sequence

1. Assemble the chassis and check the base robot according to the [MBot Classic assembly manual](https://mbot.robotics.umich.edu/docs/hardware/classic/assembly/) (for the ROS model, follow the [course hardware setup](https://rob550-docs.github.io/docs/botlab/mbot-hardware-setup-Pi5.html) for its wiring changes). Disconnect all power before adding the lift.
2. Print and inspect the v7 rail, pinion and rack. Remove any support remnants; reject cracked or warped parts. Make sure the rack slides freely in the rail without excess play.
3. Fit the guide rail to the front of the robot as oriented in the assembly render. Attach the servo to its mount, align the pinion with the rack teeth, and secure the pinion to the correct servo output. Verify the actual fasteners and mount geometry before tightening; these are CAD-based assembly instructions, not a complete fastener-level BOM.
4. With power off and torque disabled, fit the rack into the guide rail; teeth face the pinion and prongs face forward. Ensure the rack stays retained through the intended range. Test free movement and full clearance from wheels, camera, LiDAR, wiring and base.
5. Set the fork all the way down. Verify prongs align with the pallet slots, then do the electrical and unloaded calibration checks below. Never force a powered servo or put fingers in the rack/pinion.

## Electrical integration

Use the [course wiring and servo guide](https://rob550-docs.github.io/docs/botlab/how-to-guide/mbot-servo-lib-guide.html) for the exact connector orientation, supported servo model and voltage. Follow the [course Pi 5 system setup](https://rob550-docs.github.io/docs/botlab/mbot-system-setup-Pi5.html) before first power-on.

```mermaid
flowchart LR
  P[Pi 5] <-->|USB micro-ROS| C[RP2040 control board]
  C --> M[Drive motors]
  M --> E[Encoders]
  E --> C
  L[LiDAR] --> P
  K[Camera] --> P
  P <-->|UART through adapter| S[Dynamixel servo]
  C -->|Approved SV power connection| S
  S --> G[Pinion / rack / guide rail]
```

The servo power goes to a verified control-board SV supply; the Pi UART adapter handles control signals. Follow the servo guide's RX/TX/CTL and 3.3 V logic pin diagram (do not infer pin assignments from wire colors alone). Confirm common ground, polarity and servo voltage rating. The Pi—not Pico firmware—commands the fork through `mbot_servo_lib`.

## Unloaded fit and calibration

For the project's v7 fork, [forklift.yaml](../software/mbot_ros_labs/mbot_competition/config/forklift.yaml) contains measured values: −41.3 counts/mm, 140 mm configured travel, 95 mm carry height, 139 mm raise height and 124.5 mm release height. **These do not transfer automatically to another robot.** The mechanical jog README uses a 135 mm test movement; the current competition config uses a 140 mm configured travel. Verify the true safe travel before using either; never command the maximum until smaller steps move freely.

1. Configure the Pi UART and install the servo library as in [software setup](../software/README.md#servo-library).
2. Connect a single servo for ID verification; use the library's `tests/check_servo_id.py`. Ensure servo model, voltage and ID match the fork controller.
3. Support the fork against falling, then run `python3 servo_jog.py [servo_id]` from [forklift/](../software/mbot_ros_labs/forklift). With torque off, set bottom mechanically and record it with `b`. Test small increments first. The project's script uses extended-position control. Verify physical displacement and stop immediately for binding, strain or overload.
4. Measure and verify the sign and magnitude of counts/mm. Recheck loaded clearances, fork travel, pallet alignment, stability and emergency stop. Keep fingers clear; use an empty operating zone and keep an accessible power cutoff.
5. The competition config has hardware enabled in the original source. Set `enable_hardware: false` until the checks are complete; re-enable only for a supervised hardware test. Lower the fork fully before every Event 3 launch because the controller treats its startup position as bottom.

Remove the rack (with power off) for preliminary warehouse exploration if it would obstruct turns; reinstall it with the fork down for the scored mission. See [Event 3](../software/mbot_ros_labs/mbot_competition/EVENT3.md) and the [forklift jog guide](../software/mbot_ros_labs/forklift/README.md).

## Demonstrations

- [Hardware assembly walkthrough (MP4)](demos/hardware-assembly.mp4) — CAD-derived, not live assembly footage.
- [Official base assembly instructions](https://mbot.robotics.umich.edu/docs/hardware/classic/assembly/) and [wiring manual](https://mbot.robotics.umich.edu/docs/hardware/classic/assembly/mbot-wiring/).
- [Official servo setup and three-mode demo video](https://rob550-docs.github.io/docs/botlab/how-to-guide/mbot-servo-lib-guide.html#how-to-use).
- [Team demo playlist](https://www.youtube.com/playlist?list=PLVaDC46q73qk) — ten verified playlist entries; see [competition video index](../results/COMPETITION_VIDEOS.md).
- [Servo control modes video on YouTube](https://www.youtube.com/watch?v=gJAQZfpep1g) — embedded by the official servo guide; playback not independently verified.
