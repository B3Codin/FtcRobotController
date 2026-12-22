package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.hive.HiveSolver.Pose;

import java.util.List;

/** Adds flat-map MegaTag1 corrections to V5's field pose without writing to Pinpoint. */
public final class HiveTeleOpLocalizer {
    public enum Alliance {
        RED(0), BLUE(1);

        final int pipeline;

        Alliance(int pipeline) {
            this.pipeline = pipeline;
        }

        // V5 places field center at (+72, -72) inches. Both alliances aim at the
        // goals on their local +Y side. The flat maps put red at -Y and blue at +Y,
        // so red needs a half-turn of both translation and heading.
        Pose toArena(Pose centered) {
            double sign = this == RED ? -1 : 1;
            return new Pose(72 + sign * centered.x, -72 + sign * centered.y,
                    HiveSolver.wrap(centered.heading + (this == RED ? Math.PI : 0)));
        }
    }

    private static final int MAX_FRAME_MS = 200;
    private final Alliance alliance;
    private Limelight3A camera;
    private HiveFusion filter;
    private double lastTimestamp = Double.NaN;
    private long frameReceived;
    private String status = "Pinpoint only";

    public HiveTeleOpLocalizer(Alliance alliance) {
        this.alliance = alliance;
    }

    public int pipeline() { return alliance.pipeline; }
    public String status() { return status; }
    public int corrections() { return filter == null ? 0 : filter.corrections; }

    /** Run the blocking pipeline switch once during INIT. The drive loop only reads cached results. */
    public void start(HardwareMap hardwareMap) {
        try {
            camera = hardwareMap.tryGet(Limelight3A.class, "limelight");
            if (camera == null) {
                status = "Pinpoint only - no camera";
                return;
            }
            camera.setPollRateHz(100);
            camera.start();
            if (!camera.isRunning() || !camera.pipelineSwitch(pipeline())) {
                status = "Pinpoint only - camera or pipeline failed";
                stop();
            }
        } catch (RuntimeException failure) {
            status = "Pinpoint only - " + failure.getClass().getSimpleName();
            stop();
        }
    }

    public void stop() {
        if (camera == null) return;
        try {
            camera.stop();
        } catch (RuntimeException failure) {
            status = "Camera stop failed";
        } finally {
            camera = null;
        }
    }

    /** Called once per Pinpoint update, including INIT, after V5's startup pose readback. */
    public Pose2D update(Pose2D pinpoint, boolean ready) {
        if (camera == null) return pinpoint;
        LLResult result;
        try {
            result = camera.getLatestResult();
        } catch (RuntimeException failure) {
            result = null;
        }
        return update(pinpoint, ready, result, System.nanoTime());
    }

    Pose2D update(Pose2D pinpoint, boolean ready, LLResult result, long now) {
        Pose odo = new Pose(pinpoint.getX(DistanceUnit.INCH), pinpoint.getY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.RADIANS));
        if (!ready || !odo.finite()) {
            filter = null;
            status = "Waiting for Pinpoint";
            return pinpoint;
        }
        if (filter == null) filter = new HiveFusion();
        filter.record(now, odo);
        if (!filter.initialized()) filter.seedFromOdometry();
        readVision(result, now);

        if (corrections() == 0) return pinpoint;
        // Even without a new fix, project the last correction through all subsequent motion.
        Pose pose = filter.fused();
        return new Pose2D(DistanceUnit.INCH, pose.x, pose.y, AngleUnit.RADIANS, pose.heading);
    }

    private void readVision(LLResult result, long now) {
        if (result == null) {
            status = "No camera data";
            return;
        }
        long age = result.getStaleness();
        double latency = result.getCaptureLatency() + result.getTargetingLatency();
        if (!newFrame(now, result.getPipelineIndex(), result.getTimestamp(), age, latency)) return;
        int count = result.getBotposeTagCount();
        List<FiducialResult> tags = result.getFiducialResults();
        if (!result.isValid() || tags == null || tags.isEmpty() || count <= 0) {
            status = "No mapped tags";
            return;
        }
        int[] ids = new int[tags.size()];
        for (int i = 0; i < ids.length; i++) ids[i] = tags.get(i).getFiducialId();
        Pose3D raw = result.getBotpose(); // The Limelight already applies the fixed camera mount.
        Position p = raw.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles angles = raw.getOrientation();
        HiveSolver solution = HiveSolver.solve(p.x, p.y, p.z, angles.getYaw(AngleUnit.RADIANS),
                angles.getPitch(AngleUnit.RADIANS), angles.getRoll(AngleUnit.RADIANS),
                alliance == Alliance.BLUE, ids, count);
        long exposure = now - Math.round((latency + age) * 1e6);
        double range = result.getBotposeAvgDist();
        if (!solution.eligible) {
            status = solution.reason;
        } else if (!Double.isFinite(range) || range <= 0) {
            status = "Missing MT1 range";
        } else {
            status = filter.observe(exposure, alliance.toArena(solution.selected.pose), count, range);
        }
    }

    private boolean newFrame(long now, int receivedPipeline, double timestamp, long age, double latency) {
        if (receivedPipeline != pipeline()) {
            status = "Wrong pipeline";
            return false;
        }
        // Polling the same frame can refresh the SDK receive time. Use the camera stamp
        // for uniqueness, and the Control Hub's monotonic clock for odometry history.
        boolean fresh = timestamp != lastTimestamp;
        if (fresh) {
            lastTimestamp = timestamp;
            frameReceived = now;
        }
        if (!Double.isFinite(timestamp) || timestamp <= 0 || age < 0 || !Double.isFinite(latency)
                || latency < 0 || latency + age > MAX_FRAME_MS
                || now - frameReceived > MAX_FRAME_MS * 1_000_000L) {
            status = "Stale frame";
            return false;
        }
        return fresh;
    }
}
