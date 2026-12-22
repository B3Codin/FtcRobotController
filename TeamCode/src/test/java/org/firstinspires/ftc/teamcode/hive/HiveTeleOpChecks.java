package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.hive.HiveSolver.Pose;
import org.firstinspires.ftc.teamcode.hive.HiveTeleOpLocalizer.Alliance;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/** Run with the FTC SDK and a working org.json (e.g. Android Studio's layoutlib.jar). */
public final class HiveTeleOpChecks {
    private static final long MS = 1_000_000L;
    private static int checks;

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
        checks++;
    }

    private static void near(double actual, double expected) {
        check(Math.abs(actual - expected) < 1e-6, actual + " != " + expected);
    }

    private static Pose2D odometry(double inchesX) {
        return new Pose2D(DistanceUnit.MM, inchesX * 25.4, -55 * 25.4, AngleUnit.DEGREES, 0);
    }

    // Exercise the SDK's actual ID, pose, latency and range decoding with deterministic age.
    private static final class Frame extends LLResult {
        Frame(JSONObject data) throws JSONException { super(data); }
        @Override public long getStaleness() { return 30; }
    }

    // Simulate a level robot facing local +X on either side of the field, looking at
    // a tipped HIVE. cl + tl + age = 50 ms. Botpose uses meters and roll/pitch/yaw degrees.
    private static JSONObject frame(Alliance side, int stamp, double inchesX) throws JSONException {
        boolean red = side == Alliance.RED;
        double x = red ? 72 - inchesX : inchesX - 72;
        double t = Math.toRadians(red ? -30 : 30);
        double rawX = Math.cos(t) * x + Math.sin(t) * HiveSolver.H;
        double rawZ = HiveSolver.H + Math.sin(t) * x - Math.cos(t) * HiveSolver.H;
        JSONArray pose = new JSONArray().put(rawX * 0.0254).put((red ? -17 : 17) * 0.0254)
                .put(rawZ * 0.0254).put(0).put(-30).put(red ? 180 : 0);
        JSONArray tags = new JSONArray();
        for (int i = 0; i < 4; i++) tags.put(new JSONObject().put("fID", (red ? 34 : 42) + i));
        return new JSONObject().put("pID", red ? 0 : 1).put("v", 1).put("ts", stamp)
                .put("cl", 5).put("tl", 15).put("Fiducial", tags).put("botpose", pose)
                .put("botpose_tagcount", 4).put("botpose_avgdist", 1.8);
    }

    private static double exercise(Alliance side) throws JSONException {
        HiveTeleOpLocalizer localizer = new HiveTeleOpLocalizer(side);
        check(localizer.pipeline() == (side == Alliance.RED ? 0 : 1), "Pipeline");
        Pose2D start = odometry(20);
        check(localizer.update(start, true) == start, "Absent camera must keep V5 pose");
        Frame fix = new Frame(frame(side, 1, 24));
        check(localizer.update(start, false, fix, 0) == start, "Wait for startup readback");
        check(localizer.update(start, true, null, 10 * MS) == start, "Start with handoff");
        Pose2D moved = odometry(24);
        Pose2D fused = localizer.update(moved, true, fix, 110 * MS);
        check(localizer.corrections() == 1, "First correction: " + localizer.status());
        double corrected = fused.getX(DistanceUnit.INCH);
        check(corrected > 24 && corrected < 26, "Blend at exposure and replay further motion");
        near(fused.getY(DistanceUnit.MM), -55 * 25.4);
        near(fused.getHeading(AngleUnit.DEGREES), 0);
        near(moved.getX(DistanceUnit.INCH), 24);
        localizer.update(moved, true, fix, 150 * MS);
        check(localizer.corrections() == 1, "Do not double-count USB polls");
        near(localizer.update(odometry(30), true, null, 250 * MS).getX(DistanceUnit.INCH), corrected + 6);
        localizer.update(odometry(30), true, fix, 350 * MS);
        check(localizer.status().contains("Stale"), "Frozen timestamp");
        localizer.update(odometry(30), true, new Frame(frame(side, 2, 31)), 410 * MS);
        check(localizer.corrections() == 2, "Resume after tag loss");
        localizer.update(start, false, null, 420 * MS);
        check(localizer.update(start, true, null, 430 * MS) == start, "Reset on lost readiness");
        return corrected;
    }

    private static void rejection() throws JSONException {
        Alliance red = Alliance.RED;
        HiveTeleOpLocalizer localizer = new HiveTeleOpLocalizer(red);
        Pose2D start = odometry(20);
        localizer.update(start, true, null, 0);
        JSONObject[] rejected = {
                frame(red, 1, 52), // Jump from the V5 starting pose on the very first fix.
                frame(red, 2, 22).put("pID", 1),
                frame(red, 3, 22).put("tl", 170),
                frame(red, 4, 22).put("botpose_tagcount", 1),
                frame(red, 5, 22).put("botpose_avgdist", 0),
                frame(red, 6, 22).put("v", 0),
                frame(Alliance.BLUE, 7, 22).put("pID", 0),
                frame(red, 8, 22).put("botpose", new JSONArray("[1.27,-0.4318,0,0,0,180]"))
        };
        for (int i = 0; i < rejected.length; i++) {
            Pose2D result = localizer.update(start, true, new Frame(rejected[i]), (100 + i * 20) * MS);
            check(result == start && localizer.corrections() == 0, "Accepted invalid frame " + i);
        }
    }

    private static void headingCorrection(Alliance side) throws JSONException {
        for (double error : new double[] {-26, -10, 10, 26}) {
            HiveTeleOpLocalizer localizer = new HiveTeleOpLocalizer(side);
            Pose2D prior = new Pose2D(DistanceUnit.INCH, 24, -55, AngleUnit.DEGREES, error);
            localizer.update(prior, true, null, 0);
            Pose2D pose = localizer.update(prior, true, new Frame(frame(side, 1, 24)), 100 * MS);
            if (Math.abs(error) > 25) {
                check(pose == prior && localizer.corrections() == 0, "Reject first-frame heading jump");
            } else {
                double fraction = pose.getHeading(AngleUnit.DEGREES) / error;
                check(fraction > 0 && fraction < 1, "Heading moves toward vision without snapping");
                near(pose.getX(DistanceUnit.INCH), 24);
                near(pose.getY(DistanceUnit.INCH), -55);
            }
        }
    }

    public static void main(String[] args) throws JSONException {
        for (int degrees = -180; degrees < 180; degrees += 15) {
            double h = Math.toRadians(degrees);
            Pose red = Alliance.RED.toArena(new Pose(-25, -13, h + Math.PI));
            Pose blue = Alliance.BLUE.toArena(new Pose(25, 13, h));
            near(red.x, 97);
            near(red.y, -59);
            near(blue.x, red.x);
            near(blue.y, red.y);
            near(HiveSolver.wrap(red.heading - h), 0);
            near(HiveSolver.wrap(blue.heading - h), 0);
        }
        near(exercise(Alliance.RED), exercise(Alliance.BLUE));
        for (Alliance side : Alliance.values()) headingCorrection(side);
        rejection();
        System.out.println("Passed " + checks + " V6 HIVE TeleOp checks.");
    }
}
