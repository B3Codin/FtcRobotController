# BIOBUZZ HIVE localization test

Use **HIVE - MT1 Localization Test** in the Driver Station TeleOp list. This test never commands motors or changes Pinpoint's pose. It works without Pinpoint. First check the camera with the robot stationary, then try the optional odometry comparison.

## TeleRedV6 and TeleBlueV6

V6 keeps the V5 controls and uses the corrected pose for field-relative drive, turret aiming and automatic flywheel RPM. Corrections start automatically during INIT once Pinpoint confirms the V5 starting pose or autonomous handoff. Gamepad 1 A still resets only the driver heading. **V6 can drive the robot after START.**

- Use the camera setup below with a fixed chassis mount. **TeleRedV6** selects pipeline **0** and **TeleBlueV6** selects **1**. If you move the pipelines, update both the test and the slots in [HiveTeleOpLocalizer.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/HiveTeleOpLocalizer.java).
- Check **Limelight** on the Driver Station for the selected pipeline, status and accepted correction count. A missing camera leaves V5 odometry in control. When tags disappear, Pinpoint keeps tracking from the last correction. The filter never writes a correction to the device.
- The first fix must also agree with the predicted pose within 15 inches and 25°. If the count stays at zero with a jump warning, check the starting pose, saved handoff and map orientation. With the robot stationary, verify the displayed position and heading against a known mark on each alliance before driving.
- The conversion places field center at (+72, −72) inches in V5 coordinates. Red rotates the flat map by 180° and blue keeps the map axes. This puts each alliance's goals on the positive Y side of center in its own frame. The V6 tracking CSV records raw Pinpoint in `local_x_mm,local_y_mm` and the pose used for aiming in `field_x_mm,field_y_mm,heading_ccw_deg`.

## 1. Prepare the Limelight 3A

1. Plug the 3A into a computer using a USB data cable. Open [limelight.local:5801](http://limelight.local:5801) or use Limelight Hardware Manager. See the [3A quick start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a).
2. **Export any pipelines and maps you want to keep before editing.** The older Smart Group aiming test in this project uses slot 0. To keep those settings active, choose two unused slots and edit `RED` and `BLUE` in [HiveLocalizationTest.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/HiveLocalizationTest.java) to match.
3. Create two AprilTag pipelines. Upload the matching flat map while editing each slot. If the interface uses a map library, select the uploaded map for that pipeline. Save, switch away, then return and confirm the selected map and ID filter. Do this for both slots.

| Setting | Pipeline 0 | Pipeline 1 |
|---|---|---|
| Suggested nickname | HIVE Red | HIVE Blue |
| ID Filters | `30,31,32,33,34,35,36,37` | `38,39,40,41,42,43,44,45` |
| Field map | [BIOBUZZ_HiveFlat_Red.fmap](BIOBUZZ_HiveFlat_Red.fmap) | [BIOBUZZ_HiveFlat_Blue.fmap](BIOBUZZ_HiveFlat_Blue.fmap) |

Choose the alliance once. Leave all eight IDs enabled even when only four face you. Do not change pipelines when the HIVE tips.

The included maps come from [BluePower Robotics 19725](https://github.com/BluePowerRobotics/Team19725_BIOBUZZ/tree/2696ad215547a5627a222c5e67547fcb68ea1833/fmaps). Each has eight 82.5 mm tags with centers at Z = 1.075 m when flat. The files retain the upstream field length/width metadata, which is larger than an FTC field. Check the tag positions against measured field marks rather than judging scale from the viewer background. The solver uses the centered tag coordinates and does not read those dimensions.

## 2. Enter these settings in both slots

Some labels vary by Limelight OS version. Leave unlisted settings at their defaults for the first test.

| Tab or setting | Starting value | Reason |
|---|---|---|
| Input → Pipeline Type | Fiducial Markers / AprilTag | Detect AprilTags |
| Resolution | 1280 × 960, full image, 1× zoom | More pixels on the tags |
| Sensor gain | 15 | Starting point for indoor testing |
| Black level | 0 | Start with the standard AprilTag setting |
| Exposure | Start with the pipeline default | Shorten until movement looks sharp. If tags disappear at the farthest test point, increase it a little. Record the setting under field lighting. |
| Crop | Full frame | Keep both ends of the moving HIVE in view |
| Standard → Family | AprilTag Classic 36h11 | Matches both files |
| Marker size | **82.5 mm** | Use 0.0825 only for a field labeled meters |
| Detector downscale | 2× | Start here. Try 1× if distant tags drop out. |
| Area / other detection filters | Defaults, no extra minimum area | Check detection before excluding small tags |
| Priority / single-ID targeting | No priority, no single-ID restriction | Preserve the eight-ID list |
| Smart Target Grouping | Off | This test reads robot pose, not a group center |
| Advanced → Full 3D | **On** | Enables field pose |
| Snap to Ground / constrain robot Z | **Off** | The solver needs the unrestricted height error |
| Localization, if selectable | MegaTag1 | The OpMode uses `getBotpose()` and sends no external yaw |
| POI / target offsets | 0, 0, 0 and map POI off | No aiming offset needed |
| Output → JSON results, if available | On | FTC reads results over USB |

The [AprilTag settings guide](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags) covers resolution, gain, exposure, ID filters and downscale. The [FTC programming guide](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming) covers Full 3D and MegaTag1. These are starting settings, not a measured lighting calibration.

## 3. Measure the camera mount

Set the camera pose in **robot space**. Use the same values for both pipelines. Measure from the center of the chassis footprint projected onto the floor to the camera lens. Keep the camera fixed relative to the chassis. If it sits on a turret, lock it at the measured angle for this test.

The example column comes from the project's older [LimelightLocalizationTest](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/LimelightLocalizationTest.java). **Use it only if it matches the actual installation.** The new code does not apply these offsets again.

| Field | Example | How to check |
|---|---:|---|
| Forward | +0.050 m | Lens 5 cm ahead of chassis center |
| Right | 0.000 m | Centered left to right. Follow the label if the UI instead asks for left. |
| Up | +0.200 m | Lens 20 cm above the floor |
| Roll | 0° | Camera level side to side |
| Pitch | +30° | Optical axis 30° above horizontal, or 60° from vertical, with positive-up pitch |
| Yaw | 0° | Camera looks straight ahead when viewed from above |

Convert inches to meters by multiplying by 0.0254. The [robot-space origin](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems) is on the floor. Confirm the rendered camera points up for an upward mount. Follow the displayed sign convention if your firmware labels pitch differently. See Limelight's [camera pose example](https://docs.limelightvision.io/docs/docs-limelight/apis/limelight-lib).

**Do not put 43.95 in the camera height field.** That is the assumed height in inches of the HIVE pivot. Verify it on the field and edit `H` in [HiveSolver.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/HiveSolver.java) if needed. It is separate from both lens height and tag center height.

## 4. Run the stationary test first

1. Connect the 3A to the Control Hub's blue USB 3.0 port. Scan in Configure Robot and name the Ethernet device `limelight`. The optional Pinpoint device name is `odo`.
2. Install TeamCode normally. Choose **HIVE - MT1 Localization Test**, then **INIT**. Telemetry runs during INIT and after START. D-pad **left** selects red and **right** selects blue on gamepad 1. Press again to retry a failed switch.
3. Mark a known position for the center of the robot. Aim the camera at several tags from one bank. Start well away from X = 0. Use field-center coordinates in inches, with heading in degrees. Write down the expected X, Y and heading.
4. With the robot fixed, compare both stable HIVE positions and the flat position wherever tags are visible. Use the same robot mark throughout. Repeat on another mark and with the other alliance when available.

| Driver Station line | What to look for |
|---|---|
| Detected IDs / MT1 used | Correct alliance and at least two mapped tags for fusion |
| Avg range / cl+tl / age | Range in meters, capture plus processing latency and cached-result age in milliseconds |
| Raw XYZ and yaw/pitch/roll | A flat HIVE should give Z near zero. A tilted HIVE can make Z large or negative. |
| +X and −X | Two possible floor positions. Each has a required tilt and a residual robot lean after correction. Lower level error is better. |
| HIVE tilt | Signed degrees. Positive means the positive-X end is lower. |
| Corrected X/Y/yaw | Should remain near the measured floor mark as the HIVE tips. Compare to the tape measure as well as to the previous reading. |
| Vision gate | Explains why a frame can or cannot enter the filter. A corrected pose may still be shown for diagnostics. |

### What a good reading looks like

In an ideal simulation at X = +48 in with a +30° HIVE, raw X is about 63.54 in and raw Z is about 29.89 in. The accepted floor solution recovers X = +48 in. This is a math check, not a promised accuracy or a required shooting position.

If raw Z stays exactly zero as the HIVE tips, check Snap to Ground and the selected map. If Z is consistently far from zero with the HIVE level, check mount units, pitch sign, measured height and the map before tuning the filter. If IDs appear but MT1 used stays zero, check the active map and Full 3D.

## 5. Optional Pinpoint and EKF test

Pinpoint must already have the correct pod resolution, directions and offsets for this robot and report READY. This diagnostic reads the existing device configuration and does not recalibrate the IMU, reset Pinpoint, or set its position. With no Pinpoint you still get the entire vision test.

1. Check **Pinpoint local** by gently pushing forward, left and turning counterclockwise. With the correct configuration these correspond to forward, left and positive heading in the robot's initial frame. A pre-existing heading rotates the displayed X/Y axes.
2. Press **START**. Keep still with a trustworthy corrected reading and **Eligible** showing. Tap **A** to arm alignment. The first eligible new frame with odometry history supplies the field origin and heading for both estimates. This assumes that first frame is accurate. It cannot independently validate the starting pose.
3. **Pinpoint field** is odometry alone after that one alignment. **Fused now** uses subsequent accepted measurements. Push the robot a measured distance, cover the camera, then uncover it. Both estimates should keep moving during the blackout. The EKF update count should resume only when new good frames arrive.
4. **B** clears the software alignment. A pipeline change or loss of Pinpoint readiness also clears it. To recover from a bad initial fix or repeated large jumps, verify the robot's physical position and use B, then A again while stopped.

### Why updates pause

- No fresh frame within 200 ms, wrong pipeline, no mapped pose or invalid range.
- No floor intersection, both candidates plausible, required tilt over 35°, residual lean over 10°, or position outside ±72 in.
- Absolute tilt at or below 23° is diagnostic only. A level HIVE can still give a good raw pose.
- Fewer than two mapped tags or unexpected IDs. For positive tilt the expected raised bank is red 30–33 or blue 42–45. For negative tilt it is red 34–37 or blue 38–41. Check the sign and tag IDs on the real mechanism if this gate always fails.
- After alignment, a difference over 15 in or 25° is rejected. There is no automatic wide reacquisition in this test.

The [test filter](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hive/HiveFusion.java) uses Pinpoint motion, a three-state EKF and experimental uncertainty values scaled by tag count and distance. Exposure time is estimated from capture latency, processing latency and SDK result age. USB transfer time is not independently measured. This is a diagnostic baseline based on [BluePower's geometry](https://github.com/BluePowerRobotics/Team19725_BIOBUZZ/blob/2696ad215547a5627a222c5e67547fcb68ea1833/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Processors/VisionLocalizer/OneMap_MT1Localizer.md). Verify repeatability on your field before using these estimates to drive or aim.
