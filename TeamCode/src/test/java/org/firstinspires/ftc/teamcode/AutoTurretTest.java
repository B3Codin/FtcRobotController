package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Exercise the shared autonomous shot controller with a simulated Hub counter and clock. */
public final class AutoTurretTest {
    private static int checks;
    private int rawTicks;
    private double now;
    private final AutoTurret turret = new AutoTurret(() -> rawTicks, () -> now);

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-8, message + ": expected " + expected + ", got " + actual);
    }

    private AutoTeleopState snapshot() {
        return new AutoTeleopState(0, 0, 0, turret.sampleForHandoff());
    }

    private void throughZero(int direction) {
        // Start close to the signed counter boundary and cross it in both directions.
        int zero = direction > 0 ? Integer.MIN_VALUE + 10 : Integer.MAX_VALUE - 10;
        rawTicks = zero;
        turret.zero();
        rawTicks -= direction * (30720 + 512);
        AutoTeleopState saved = snapshot();
        // At heading zero, the pivot is 48 mm behind the robot, facing the front goal.
        Pose forward = new Pose(1000, -1494, 0);
        expect(turret.beginAim(forward), "Capture the forward goal");
        near(turret.angleDegrees(), direction > 0 ? 354 : 6, "Auto displays a wrapped angle");
        near(turret.errorDegrees(), direction * 6, "Telemetry shows the short turn");
        expect(turret.updateAim() * direction > 0, "Aim toward zero along the short arc");
        rawTicks += direction * 512;
        now += 0.1;
        near(turret.updateAim(), 0, "A full turn is aligned with zero");
        expect(turret.aligned(), "The shot can proceed");

        TeleBlueV5.TurretTracking blue = new TeleBlueV5.TurretTracking();
        TeleRedV5.TurretTracking red = new TeleRedV5.TurretTracking();
        blue.onStart(80, 0, false, false, false, saved);
        red.onStart(5000, 0, false, false, false, saved);
        near(blue.angleDegrees(), direction > 0 ? 354 : 6, "Blue restores the wrapped auto bearing");
        near(red.angleDegrees(), blue.angleDegrees(), "Red restores the same bearing");

        expect(!turret.beginAim(null), "Unavailable pose prevents aim");
        expect(!turret.aligned(), "Invalid shot cannot inherit previous alignment");
        near(turret.updateAim(), 0, "Unavailable pose keeps power off");
    }

    private void rearShot() {
        turret.zero();
        rawTicks = 30720 + 14848; // 174 degrees after one full turn
        Pose rear = new Pose(1600, -1494, 0);
        expect(turret.beginAim(rear), "Capture a goal directly behind the chassis");
        near(turret.errorDegrees(), 6, "Aim forward six more degrees");
        expect(turret.updateAim() > 0, "The rear bearing is reachable");
        now += 0.1;
        rawTicks += 512;
        near(turret.updateAim(), 0, "Stop at 180 degrees");
        expect(turret.aligned(), "Rear shot ready");
        expect(!turret.beginAim(new Pose(1481, -1494, 0)), "Coincident pivot and goal prevent aim");
        near(turret.updateAim(), 0, "Invalid bearing keeps power off");

        expect(turret.beginAim(new Pose(1481, -1594, 0)), "Capture a 270-degree goal");
        near(turret.targetDegrees(), 270, "Auto displays a wrapped target");
        expect(turret.updateAim() > 0, "Move clockwise from 180 to 270 degrees");
        now += 1.1;
        near(turret.updateAim(), 0, "A stalled autonomous turret stops");
        expect(!turret.aligned(), "Stall is not alignment");
        near(turret.updateAim(), 0, "The fault stays latched until the next shot");
    }

    public static void main(String[] args) {
        new AutoTurretTest().throughZero(1);
        new AutoTurretTest().throughZero(-1);
        new AutoTurretTest().rearShot();
        System.out.println("Passed " + checks + " autonomous turret checks.");
    }
}
