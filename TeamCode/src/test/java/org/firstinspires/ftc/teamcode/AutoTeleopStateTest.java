package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.util.Properties;

/** File persistence and both V4 startup paths, without robot hardware. */
public final class AutoTeleopStateTest {
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360.0;
    private static final TurretAimController.Settings SETTINGS = new TurretAimController.Settings(
            0.0075, 0, 0.0015, 0.08, 0, 0.35, 0.2, 0.35, 380, 2);
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-8,
                message + ": expected " + expected + ", got " + actual);
    }

    private static void sameState(AutoTeleopState actual, AutoTeleopState expected) {
        near(actual.xMm, expected.xMm, "File preserves field X in mm");
        near(actual.yMm, expected.yMm, "File preserves field Y in mm");
        near(actual.headingDegrees, expected.headingDegrees, "File preserves robot heading");
        near(actual.turretAngleDegrees, expected.turretAngleDegrees, "File preserves unwrapped turret angle");
        expect(actual.savedAtMillis == expected.savedAtMillis, "File preserves sample time");
    }

    private static void files() throws Exception {
        File root = Files.createTempDirectory("auto-teleop-state-test").toFile();
        File documents = new File(root, "Documents/FTC");
        File fallback = new File(root, "FIRST/data");
        expect(AutoTeleopState.load(documents, fallback) == null, "Missing file leaves teleop defaults available");
        AutoTeleopState first = new AutoTeleopState(2322.576, -231.394, -179.75, 185.5, 1000);
        File firstFile = first.save(documents, fallback);
        expect(firstFile.equals(new File(documents, AutoTeleopState.FILE_NAME)), "Documents is preferred");
        sameState(AutoTeleopState.load(documents, fallback).state, first);

        AutoTeleopState second = new AutoTeleopState(2100, -999, 47, -183.25, 2000);
        second.save(documents, fallback);
        sameState(AutoTeleopState.load(documents, fallback).state, second);

        File blocked = new File(root, "not-a-directory");
        expect(blocked.createNewFile(), "Create unavailable primary directory fixture");
        AutoTeleopState third = new AutoTeleopState(1000, -3000, 90, 45, 3000);
        expect(third.save(blocked, fallback).equals(new File(fallback, AutoTeleopState.FILE_NAME)),
                "Inaccessible Documents falls back to FTC data");
        sameState(AutoTeleopState.load(documents, fallback).state, third);
        expect(AutoTeleopState.load(documents, fallback).file.getParentFile().equals(fallback),
                "Newer fallback takes precedence over old Documents state");

        for (String invalid : new String[] {"NaN", "Infinity", "not a number", ""}) {
            Properties values = new Properties();
            values.setProperty("version", "1");
            values.setProperty("savedAtMillis", "4000");
            values.setProperty("xMm", "123");
            values.setProperty("yMm", "456");
            values.setProperty("headingDegrees", "78");
            if (!invalid.isEmpty()) values.setProperty("turretAngleDegrees", invalid);
            try (FileOutputStream output = new FileOutputStream(firstFile)) {
                values.store(output, "Invalid state fixture");
            }
            sameState(AutoTeleopState.load(documents, fallback).state, third);
            boolean rejected = false;
            try {
                AutoTeleopState.load(documents);
            } catch (IOException e) {
                rejected = true;
            }
            expect(rejected, "Invalid/partial file is rejected: " + invalid);
        }

        boolean failed = false;
        try {
            first.save(blocked);
        } catch (IOException e) {
            failed = true;
        }
        expect(failed, "Save failure is reported when no destination is writable");
    }

    private static void poseMatches(Pose2D pose, AutoTeleopState saved) {
        near(pose.getX(DistanceUnit.MM), saved.xMm, "Pinpoint receives saved X");
        near(pose.getY(DistanceUnit.MM), saved.yMm, "Pinpoint receives saved Y");
        near(AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES) - saved.headingDegrees),
                0, "Pinpoint receives saved heading");
    }

    private static void startingPoses() {
        AutoTeleopState saved = new AutoTeleopState(2300, -1493.52, 180, 48);
        TeleRedV4.StartingPose red = new TeleRedV4.StartingPose();
        TeleBlueV4.StartingPose blue = new TeleBlueV4.StartingPose();
        near(red.pose().getX(DistanceUnit.MM), TeleRedV4.START_X_MM, "Red keeps default X without a file");
        near(blue.pose().getY(DistanceUnit.MM), TeleBlueV4.START_Y_MM, "Blue keeps default Y without a file");
        red.restore(saved);
        blue.restore(saved);
        poseMatches(red.pose(), saved);
        poseMatches(blue.pose(), saved);
        expect(!red.shouldApply(true, 0.49) && !blue.shouldApply(true, 0.49), "Calibration delay is retained");
        expect(!red.shouldApply(false, 1) && !blue.shouldApply(false, 1), "Both wait for READY");
        expect(red.shouldApply(true, 0.5) && blue.shouldApply(true, 0.5), "Both apply saved pose after calibration");
        red.confirm(true, TeleRedV4.START_X_MM, TeleRedV4.START_Y_MM, 0);
        blue.confirm(true, TeleBlueV4.START_X_MM, TeleBlueV4.START_Y_MM, 0);
        expect(!red.isInitialized() && !blue.isInitialized(), "Old default readback cannot confirm restored pose");
        red.confirm(false, saved.xMm, saved.yMm, 180);
        blue.confirm(false, saved.xMm, saved.yMm, 180);
        expect(!red.isInitialized() && !blue.isInitialized(), "Unhealthy matching readback cannot confirm pose");
        red.confirm(true, saved.xMm, saved.yMm, -180);
        blue.confirm(true, saved.xMm, saved.yMm, -180);
        expect(red.isInitialized() && blue.isInitialized(), "Equivalent wrapped headings confirm saved pose");
        expect(!red.shouldApply(true, 1) && !blue.shouldApply(true, 1), "Saved pose is applied only once");
    }

    private static void turretReferences() {
        for (double angle : new double[] {-190, -185, -45, 0, 45, 185, 190}) {
            AutoTeleopState saved = new AutoTeleopState(2300, -1493, 63, angle);
            TeleRedV4.TurretTracking red = new TeleRedV4.TurretTracking();
            TeleBlueV4.TurretTracking blue = new TeleBlueV4.TurretTracking();
            // The new raw encoder count can be unrelated to autonomous's count.
            red.onStart(-5000, 0, true, true, saved);
            blue.onStart(15000, 0, true, true, saved);
            near(red.angleDegrees(), angle, "Red restores saved angle at its current encoder count");
            near(blue.angleDegrees(), angle, "Blue restores saved angle at its current encoder count");
            near(red.update(-5000, 0.02, TeleRedV4.OdometryHealth.READY, angle,
                    true, true, false, false, SETTINGS), 0, "Red held zero button cannot erase restoration at START");
            near(blue.update(15000, 0.02, TeleBlueV4.OdometryHealth.READY, angle,
                    true, true, false, false, SETTINGS), 0, "Blue held zero button cannot erase restoration at START");
            int delta = angle > 0 ? -128 : 128;
            double movedAngle = angle + delta / TICKS_PER_DEGREE;
            red.update(-5000 + delta, 0.04, TeleRedV4.OdometryHealth.READY, movedAngle,
                    false, false, false, false, SETTINGS);
            blue.update(15000 + delta, 0.04, TeleBlueV4.OdometryHealth.READY, movedAngle,
                    false, false, false, false, SETTINGS);
            near(red.angleDegrees(), movedAngle, "Red follows encoder movement from saved angle");
            near(blue.angleDegrees(), movedAngle, "Blue follows encoder movement from saved angle");
            red.onStart(0, 0.05, false, false);
            blue.onStart(0, 0.05, false, false);
            near(red.angleDegrees(), movedAngle, "Red repeated START cannot reset restored reference");
            near(blue.angleDegrees(), movedAngle, "Blue repeated START cannot reset restored reference");
            red.update(-5000 + delta, 0.06, TeleRedV4.OdometryHealth.READY, 0,
                    false, true, false, false, SETTINGS);
            blue.update(15000 + delta, 0.06, TeleBlueV4.OdometryHealth.READY, 0,
                    false, true, false, false, SETTINGS);
            near(red.angleDegrees(), 0, "Red D-pad Down still manually zeros the turret");
            near(blue.angleDegrees(), 0, "Blue D-pad Down still manually zeros the turret");
        }
        TeleRedV4.TurretTracking red = new TeleRedV4.TurretTracking();
        TeleBlueV4.TurretTracking blue = new TeleBlueV4.TurretTracking();
        red.onStart(1234, 0, false, false, null);
        blue.onStart(-4321, 0, false, false, null);
        near(red.angleDegrees(), 0, "Red defaults to straight-ahead zero without a file");
        near(blue.angleDegrees(), 0, "Blue defaults to straight-ahead zero without a file");
    }

    public static void main(String[] args) throws Exception {
        files();
        startingPoses();
        turretReferences();
        System.out.println("Passed " + checks + " autonomous-to-V4 handoff checks.");
    }
}
