package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.hive.HiveSolver.Candidate;
import org.firstinspires.ftc.teamcode.hive.HiveSolver.Pose;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import static java.lang.Math.toDegrees;

/** Stationary / push test. No motors, Pinpoint resets, or pose writes. See doc/biobuzz/README.md. */
@TeleOp(name = "HIVE - MT1 Localization Test", group = "Sensor")
public final class HiveLocalizationTest extends LinearOpMode {
    private static final int RED = 0, BLUE = 1;
    private static final int MAX_FRAME_MS = 200;
    private int pipeline = RED;
    private double lastTimestamp = Double.NaN;
    private long frameReceived;
    private boolean armed;
    private HiveFusion filter = new HiveFusion();
    private String fusionStatus = "";

    @Override public void runOpMode() throws InterruptedException {
        Limelight3A camera = hardwareMap.get(Limelight3A.class, "limelight");
        GoBildaPinpointDriver odo = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        telemetry.setMsTransmissionInterval(100);
        camera.setPollRateHz(100);
        boolean left = false, right = false, a = false;
        try {
            camera.start();
            boolean switched = camera.pipelineSwitch(pipeline);
            while (!isStopRequested()) {
                boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right;
                boolean startFusion = isStarted() && gamepad1.a && !a;
                a = gamepad1.a;
                if ((l && !left) || (r && !right)) {
                    pipeline = l ? RED : BLUE;
                    resetFilter();
                    startFusion = false;
                    switched = camera.pipelineSwitch(pipeline);
                }
                left = l;
                right = r;
                telemetry.clear();
                telemetry.addData("D-pad L red / R blue", "%s P%d%s", pipeline == RED ? "RED" : "BLUE",
                        pipeline, switched ? "" : " | switch failed, retry");
                Pose odometry = readPinpoint(odo);
                LLResult result = camera.getLatestResult();
                long now = System.nanoTime();
                if (odometry == null || gamepad1.b) {
                    if (armed) resetFilter();
                } else {
                    if (startFusion) armed = true;
                    filter.record(now, odometry);
                }
                reportVision(result, now);
                if (odometry == null) {
                    telemetry.addData("Vision only", odo == null ? "No odo configured"
                            : "Pinpoint unavailable: " + odo.getDeviceStatus());
                } else if (!armed) {
                    telemetry.addData("Pinpoint local", format(odometry));
                    telemetry.addLine("After START: A aligns on next good frame. Hold still.");
                } else {
                    if (filter.initialized()) {
                        telemetry.addData("Pinpoint field", format(filter.pinpoint()));
                        telemetry.addData("Fused now", format(filter.fused()));
                    }
                    telemetry.addData("EKF / B clears", "%s | %d updates",
                            fusionStatus, filter.corrections);
                }
                telemetry.update();
                sleep(10);
            }
        } finally {
            camera.stop();
        }
    }

    private void resetFilter() {
        armed = false;
        filter = new HiveFusion();
        fusionStatus = "";
    }

    private Pose readPinpoint(GoBildaPinpointDriver odo) {
        if (odo == null) return null;
        odo.update();
        if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return null;
        Pose pose = new Pose(odo.getPosX(DistanceUnit.INCH), odo.getPosY(DistanceUnit.INCH),
                odo.getHeading(AngleUnit.RADIANS));
        return pose.finite() ? pose : null;
    }

    private void reportVision(LLResult result, long now) {
        if (result == null || result.getPipelineIndex() != pipeline) {
            telemetry.addData("Camera", result == null ? "No data" : "Waiting, received P" + result.getPipelineIndex());
            hold();
            return;
        }
        double stamp = result.getTimestamp();
        long age = result.getStaleness();
        double latency = result.getCaptureLatency() + result.getTargetingLatency();
        // USB polling can return the same physical frame with a new Control Hub receive time.
        boolean fresh = stamp != lastTimestamp;
        if (fresh) {
            lastTimestamp = stamp;
            frameReceived = now;
        }
        double delayMs = latency + age;
        if (!Double.isFinite(stamp) || stamp <= 0 || !Double.isFinite(latency) || latency < 0
                || age < 0 || delayMs > MAX_FRAME_MS || now-frameReceived > MAX_FRAME_MS*1_000_000L) {
            telemetry.addLine("No fresh camera frame. Check connection and latency.");
            hold();
            return;
        }
        int count = result.getBotposeTagCount();
        List<FiducialResult> tags = result.getFiducialResults();
        int[] ids = new int[tags == null ? 0 : tags.size()];
        for (int i = 0; i < ids.length; i++) ids[i] = tags.get(i).getFiducialId();
        double range = result.getBotposeAvgDist();
        telemetry.addData("Detected IDs / MT1 used", "%s / %d", Arrays.toString(ids), count);
        telemetry.addData("Avg range / cl+tl / age", "%.2f m / %.0f ms / %d ms", range, latency, age);
        if (!result.isValid() || ids.length == 0 || count <= 0) {
            telemetry.addLine(ids.length == 0 ? "No tags: check ID filter and view"
                    : "No mapped pose: check Full 3D and .fmap");
            hold();
            return;
        }
        Pose3D raw = result.getBotpose(); // MT1, not MT2. Mount compensation is done in the camera.
        Position p = raw.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles orientation = raw.getOrientation();
        double yaw = orientation.getYaw(AngleUnit.RADIANS);
        double pitch = orientation.getPitch(AngleUnit.RADIANS);
        double roll = orientation.getRoll(AngleUnit.RADIANS);
        telemetry.addData("Raw XYZ (in)", "%.2f, %.2f, %.2f", p.x, p.y, p.z);
        telemetry.addData("Raw yaw/pitch/roll (deg)", "%.1f, %.1f, %.1f",
                toDegrees(yaw), toDegrees(pitch), toDegrees(roll));
        HiveSolver solution = HiveSolver.solve(p.x, p.y, p.z, yaw, pitch, roll,
                pipeline == BLUE, ids, count);
        if (solution.plus != null) {
            reportCandidate("+X", solution.plus);
            reportCandidate("-X", solution.minus);
        }
        if (solution.selected != null) {
            telemetry.addData("HIVE tilt (deg)", "%.2f", toDegrees(solution.selected.tilt));
            telemetry.addData("Corrected X/Y/yaw", format(solution.selected.pose));
        }
        boolean goodRange = Double.isFinite(range) && range > 0;
        telemetry.addData("Vision gate", !solution.eligible ? solution.reason
                : goodRange ? "Eligible" : "Missing MT1 range");
        if (!solution.eligible || !goodRange) {
            hold();
        } else if (armed && fresh) {
            // Estimate capture on our monotonic clock. Camera timestamps have a different epoch.
            long exposure = now - Math.round(delayMs * 1e6);
            fusionStatus = filter.observe(exposure, solution.selected.pose, count, range);
        }
    }

    private void hold() {
        fusionStatus = filter.initialized() ? "Odometry only" : "Waiting for good frame";
    }

    private void reportCandidate(String label, Candidate c) {
        telemetry.addData(label, "%.1f in | tilt %.1f | level err %.1f deg",
                c.pose.x, toDegrees(c.tilt), toDegrees(c.levelError));
    }

    private static String format(Pose p) {
        return String.format(Locale.US, "%.2f, %.2f in, %.1f deg", p.x, p.y, toDegrees(p.heading));
    }
}
