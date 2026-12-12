# Robot Vision System

> FTC 16093 BioBuzz — an introduction to how our robot "sees" the field.

## Overview

Our robot uses one **Limelight 3A** smart camera. It runs its own image processing and sends finished results to the Control Hub over USB, so the robot code never handles raw pixels. Vision does two jobs:

| Job | What the camera looks for | What the robot does with it | Where it lives |
| --- | --- | --- | --- |
| **Localization** | AprilTags on the HIVE | Estimates where the robot is on the field, so it can check and correct odometry drift and keep turret aiming accurate | `TeamCode/.../subsystem/vision/` |
| **Object detection** | Game pieces (pollen) | Finds balls on the floor and plans a route to collect them in autonomous | Described in [notebook page 4](notebook/第4页_视觉自动收球与自动阶段.md) |

Most of this document covers **localization**, because that is the vision code in this repository. Object detection is summarized at the end.

---

## Part 1 — AprilTag localization

### The idea in one paragraph

Our odometry (goBILDA Pinpoint + Pedro Pathing) tracks the robot by measuring wheel and pod movement. It is fast and smooth, but small errors add up over a match: bumps, wheel slip and collisions make the robot's idea of its position *drift*. AprilTags are printed markers with unique IDs. When the camera sees one and knows where it should be on the field, it can work out where the camera itself must be. That gives us a second, **independent** position estimate. We compare it with odometry and, if they disagree for long enough, correct odometry.

The **pose** is the robot's `(x, y)` position plus its heading, the direction it is facing.

### Why BIOBUZZ needs a custom approach

Standard AprilTag localization assumes the tags are bolted to the field and never move. In BIOBUZZ that is not true. The FTC SDK release notes even say *"since BIOBUZZ AprilTags move, they are not suitable for absolute field localization."* We have two problems to solve:

1. **The HIVE tilts.** Its tags sit on CELLs that rock around a pivot. If we trusted a fixed tag map, every change in HIVE tilt would look like the *robot* had moved.
2. **Our camera rotates.** The Limelight is mounted on the turret. When the turret turns, the camera moves even if the chassis is standing still.

We solve the first problem with geometry: we model the HIVE's pivot and assume our robot is sitting **approximately level** on the floor. That assumption is enough to work out the HIVE's tilt. We solve the second problem by recording turret angles over time and undoing the turret rotation.

### The pipeline, step by step

```mermaid
flowchart LR
    A[Limelight 3A<br/>MegaTag1 pose] --> B[Quality checks]
    B --> C[Undo HIVE tilt<br/>HiveMath]
    C --> D[Undo turret rotation<br/>angle at capture time]
    D --> E[Convert to<br/>Pedro coordinates]
    E --> F[Compare with<br/>odometry]
    F --> G{Stable and<br/>consistent?}
    G -- yes --> H[Correct odometry pose]
    G -- no --> I[Report only]
```

1. **Look for the right tags.** The camera runs a pipeline chosen by alliance: **pipeline 1 for red, pipeline 0 for blue**. Red HIVE tags are IDs **30–37** and blue HIVE tags are **38–45**. Each HIVE has two CELLs with four tags each. A frame is rejected if it contains:
   - a non-HIVE tag,
   - a tag from the opposing alliance's HIVE (with `ONLY_OWN_HIVE = true`, the default),
   - tags from both CELLs of one HIVE at once, because the two CELLs are tilted differently and can't be solved together.

2. **Check the measurement.** Before a frame is used, the code checks that:
   - the camera is connected and running the expected pipeline,
   - the result is fresh, belongs to this OpMode, and the camera isn't frozen on an old frame,
   - enough tags are visible, each large enough in the image,
   - the average tag distance is within range,
   - the MegaTag1 pose isn't all zeros (all zeros means the Limelight field map doesn't include those tags).

3. **Compensate for HIVE tilt** (`HiveMath`). We start from Limelight's **MegaTag1** pose.
   - First, `toLevelMap` removes the ±30° tilt that the Limelight field map assumes for the observed CELL.
   - Then `solveFlat` solves for the HIVE's actual tilt φ around its pivot (43.95 in high). The equation has up to **two** solutions. A candidate is kept only if its tilt is within ±35° and the resulting robot pose is within 10° of level. If both pass, we pick the one closer to level.

4. **Undo the turret rotation.** A camera result describes the moment the image was **taken**, not the moment we read it. We estimate the capture time as *result age + capture latency + processing latency*. Then we **interpolate** a 64-sample history of turret angles to find where the turret was pointing at that instant. This matters: a turret turning at 90°/s moves about 9° in 100 ms.

5. **Convert to our driving coordinates.** The pose is rotated from FTC field coordinates into the Pedro Pathing frame (−90°, field origin moved to the corner). Then the code subtracts the turret angle and the turret pivot's offset from the robot centre to get the **chassis** pose.

6. **Compare with odometry.** The vision pose is compared with the current odometry pose in three ways: position error, heading error, and **aim error**, the difference in turret angle needed to hit our target. Aim error is the one we care about most. A 3-inch error straight towards the goal barely matters, but a 3-inch sideways error does.

### When vision is allowed to correct odometry

A camera can be wrong, especially with motion blur or a tag seen at a steep angle. So vision corrects odometry **only when it is very sure**:

- **The robot is still.** The chassis and turret must both be moving slowly, and the frame must have been captured *after* they slowed down.
- **There is a real disagreement.** Correction is considered only if position is off by more than 4 in, heading by more than 15°, or aim by more than 2°.
- **Several frames agree.** It needs 3 distinct frames whose corrections agree within 1.2 in and 2°. If one frame disagrees, counting starts over.
- **It is not too soon after the last correction.** There is a 300 ms cooldown.

When all conditions pass, the **average** position correction from those frames is applied. Heading is only changed if the average heading error is itself over 15° (or `ALWAYS_CORRECT_HEADING` is on). After a correction, the aiming subsystem is told to reset its state so it doesn't react to the sudden pose jump.

| Setting (`LimelightConfig`) | Default |
| --- | --- |
| Limelight poll rate | 50 Hz (polling rate, not a guaranteed frame rate) |
| Max image age | 200 ms |
| Min tags / max avg. tag distance | 1 tag / 4 m |
| Max chassis speed / turn rate | 4 in/s / 5°/s |
| Max turret rate | 20°/s |
| Correction triggers | 4 in / 15° / 2° aim |
| Confirmation | 3 frames, spread ≤ 1.2 in and 2° |
| Cooldown | 300 ms |
| HIVE pivot height / map CELL tilt / max tilt | 43.95 in / 30° / 35° |
| Level tolerance | 10° |

All of these are `@Configurable`, so they can be tuned live from the Panels dashboard.

### Using it in TeleOp

In `TeleOpSolo` (and its Red/Blue variants), the localizer runs every loop:

- **Report-only by default.** `APPLY_IN_TELEOP = false`, so drivers see what vision *would* correct, but the pose is not changed. We switch it on only after calibration has been verified on the field.
- **Paused while shooting.** While the shoot button is held, corrections pause so the turret doesn't jump mid-shot.
- **Manual request.** **D-pad up** requests a forced correction. This skips the error thresholds and cooldown, but the robot must still be still, the frames must still agree, and auto-apply must be on.

### Extra outputs

- **HIVE tilt and raised CELL.** The localizer reports the solved HIVE tilt and, above 23°, which CELL side is raised (audience side or far side). These values are available to other code, but shooting does not use them automatically yet.
- **MegaTag2 (diagnostic only).** We also feed the Limelight our odometry heading plus turret angle and display its MegaTag2 pose. MegaTag2 doesn't know about HIVE tilt and depends on odometry heading, so it is shown for comparison and **never** used for correction.

### Calibration and testing

The geometry is only as good as its inputs. These must all be correct:

- the Limelight field map,
- the camera mounting pose set in the Limelight,
- the turret zero position and direction,
- the turret pivot offsets (`AutoAimConfig.PIVOT_OFFSET_*`, currently 0),
- the FTC-to-Pedro rotation.

Two test OpModes help:

- **Limelight Raw Test** shows exactly what the camera reports.
- **Limelight Localization Test** compares vision with odometry and can hold the turret at 0° / +90° / −90°.

Our verification procedure:

1. Put the robot at a known Pedro coordinate and check that the vision chassis pose matches.
2. Turn the turret to 0°, +90° and −90° without moving the chassis. The vision chassis pose should change by less than 1 in and 2°.
3. Repeat with the HIVE in both tilt states. The reported tilt should match reality, and the level error should be small.
4. Enable auto-apply, drive a loop and return to the start to check the correction. Only then set `APPLY_IN_TELEOP = true`.

### Code guide

All in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/vision/`:

- [`LimelightLocalizer.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/vision/LimelightLocalizer.java) handles camera input, quality checks, turret history, pose conversion, correction decisions and telemetry.
- [`HiveMath.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/vision/HiveMath.java) contains the pure math: the HIVE tilt solver, the level-map transform, FTC↔Pedro conversion and turret-to-chassis conversion. It has no hardware dependencies.
- [`LimelightConfig.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystem/vision/LimelightConfig.java) holds every tunable value.
- Test OpModes are in [`tests/LimelightRawTest.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tests/LimelightRawTest.java) and [`tests/LimelightLocalizationTest.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tests/LimelightLocalizationTest.java).

---

## Part 2 — Game-piece detection (autonomous)

For autonomous ball collection, the Limelight runs a **custom-trained neural network** instead of AprilTag detection. The full write-up, with figures, is in [notebook page 4](notebook/第4页_视觉自动收球与自动阶段.md). This section is a short summary.

1. **Training.** We photographed pollen and nectar in different lighting, distances, angles and with things in the way. We labelled the images in Roboflow (3444 train / 504 validation / 252 test), trained an object-detection model on the Limelight platform and deployed it to the camera. For each detection, the camera reports a class, a confidence and the angles `(tx, ty)`.
2. **Pixels to field position.** `(tx, ty)` is treated as a 3D line of sight from the camera. It is rotated by the camera's tilt and the robot's heading, and then we find where it meets the floor. This gives each ball's field `(x, y)`.
3. **Choosing balls.** Only `yellow_pollen` on our half of the field is kept. Every 4-ball combination is scored by *balls collected per inch driven*. Targets near the walls are pulled inward, and two balls close enough to collect in one intake pass are merged into a single point.
4. **Driving.** The chosen points become a smooth Pedro path with the robot's front following the path direction, so the intake always faces the ball.

> Note: the object-detection code is not yet in this repository's `TeamCode`. This part describes the design in the engineering notebook.
