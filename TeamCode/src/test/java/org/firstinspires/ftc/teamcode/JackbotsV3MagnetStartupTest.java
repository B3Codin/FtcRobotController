package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.BAD_READ;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.READY;

/** Startup magnet entry, one-shot calibration, driver overrides, and the first goal move. */
public final class JackbotsV3MagnetStartupTest {
    private static final double TICKS_PER_DEGREE = TurretMagnetZero.TICKS_PER_DEGREE;
    private static final double MAGNET_ANGLE = 10.2494;
    private static final TurretAimController.Settings SETTINGS = new TurretAimController.Settings(
            0.0075, 0, 0.0015, 0.08, 0, 0.35, 0.2, 0.35, 380, 2);
    private static int checks;

    private static void expect(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-8,
                message + ": expected " + expected + ", got " + actual);
    }

    private static final class Rig {
        final JackbotsTeleOpv3.TurretTracking turret = new JackbotsTeleOpv3.TurretTracking();
        double now;

        Rig(boolean detectedAtStart) {
            turret.onStart(10000, 0, false, false, detectedAtStart);
        }

        double step(int ticks, boolean detected, double target) {
            return step(ticks, detected, target, READY, false, false, false, false);
        }

        double step(int ticks, boolean detected, double target, JackbotsTeleOpv3.OdometryHealth health,
                    boolean toggle, boolean zero, boolean left, boolean right) {
            now += 0.02;
            return turret.update(ticks, now, health, target, toggle, zero, left, right, detected, SETTINGS);
        }

        void capture() {
            near(step(10000, false, 45), 0.1, "Startup seeks clockwise at previous homing power");
            near(step(10020, true, 45), 0, "Capture stops for one sample to rebase motion history");
            near(turret.angleDegrees(), MAGNET_ANGLE, "Clockwise entry restores measured magnet angle");
            expect(!turret.needsMagnetSample(), "Sensor reads stop as soon as calibration is captured");
        }
    }

    private static void directionalEdges() {
        Rig r = new Rig(false);
        r.step(9990, true, 45);
        expect(r.turret.needsMagnetSample(), "Counterclockwise detection cannot calibrate");
        near(r.turret.angleDegrees(), -10 / TICKS_PER_DEGREE, "Wrong-side entry keeps provisional reference");
        r.step(10010, true, 45);
        expect(r.turret.needsMagnetSample(), "Reversing inside the zone cannot manufacture an entry edge");
        r.step(9990, false, 45);
        r.step(10000, true, 45);
        near(r.turret.angleDegrees(), MAGNET_ANGLE, "Fresh clockwise entry calibrates after wrong-side entry");
        expect(!r.turret.needsMagnetSample(), "Successful entry consumes the startup calibration");

        r = new Rig(false);
        r.step(10000, true, 45);
        expect(r.turret.needsMagnetSample(), "Stationary first detection has no clockwise approach");
        r.step(10010, true, 45);
        expect(r.turret.needsMagnetSample(), "Movement while sensor stays active does not reset");
        r.step(10020, false, 45);
        r.step(10020, true, 45);
        near(r.turret.angleDegrees(), MAGNET_ANGLE, "A delayed edge retains the last observed clockwise direction");
    }

    private static void startsOnMagnet() {
        Rig r = new Rig(true);
        near(r.step(10000, true, 45), -0.1, "Starting active backs off counterclockwise");
        near(r.turret.angleDegrees(), 0, "An active startup sensor is not an entry event");
        r.step(9950, true, 45);
        near(r.turret.angleDegrees(), -50 / TICKS_PER_DEGREE, "Angle advances while backing off the active sensor");
        near(r.step(9900, false, 45), 0, "Clearing the sensor stops before reversing");
        near(r.step(9950, false, 45), 0.1, "Re-entry approach is clockwise");
        r.step(9990, true, 45);
        near(r.turret.angleDegrees(), MAGNET_ANGLE, "Only the clockwise re-entry captures calibration");
        near(r.step(10010, true, 45), 0.3, "Initial goal move starts at 0.3 even while sensor remains active");
        near(r.turret.angleDegrees(), MAGNET_ANGLE + 20 / TICKS_PER_DEGREE,
                "Active sensor does not pin the encoder angle");
    }

    private static void singleUseAndFirstGoalMove() {
        for (int sign : new int[] {-1, 1}) {
            Rig r = new Rig(false);
            r.capture();
            double angle = MAGNET_ANGLE;
            boolean reachedGoal = false;
            int ticks = 10020;
            for (int i = 0; i < 200; i++) {
                ticks = 10020 + (int) Math.round((angle - MAGNET_ANGLE) * TICKS_PER_DEGREE);
                // Keep passing repeated sensor edges: all are ignored once startup has captured.
                double power = r.step(ticks, i % 2 == 0, sign * 45);
                near(r.turret.angleDegrees(), MAGNET_ANGLE + (ticks - 10020) / TICKS_PER_DEGREE,
                        "Later sensor activity cannot change the captured reference");
                expect(!r.turret.needsMagnetSample(), "Sensor remains disabled throughout first goal move");
                if (power == 0) {
                    expect(Math.abs(r.turret.angleDegrees() - sign * 45) <= 2, "Initial movement stops within aim tolerance");
                    reachedGoal = true;
                    break;
                }
                near(power, sign * 0.3, "Initial goal movement uses 0.3 in either direction");
                angle += power * 180 * 0.02;
            }
            expect(reachedGoal, "Initial movement reaches its goal");
            r.step(ticks, true, sign * 90);
            expect(!"STARTUP_GOAL".equals(r.turret.controller.phase), "Later aim uses the normal controller");
            r.turret.onStart(0, r.now, false, false, true);
            expect(!r.turret.needsMagnetSample(), "Repeated START cannot re-arm the sensor");
            r.step(ticks, false, sign * 90, READY, false, true, false, false);
            near(r.turret.angleDegrees(), 0, "D-pad Down still sets a manual zero after magnet calibration");
            r.step(ticks + 20, true, sign * 90);
            near(r.turret.angleDegrees(), 20 / TICKS_PER_DEGREE, "Magnet cannot undo the later manual zero");
            expect(!r.turret.needsMagnetSample(), "Manual reset never re-arms magnet reads");
        }
    }

    private static void interruptions() {
        for (int command = 0; command < 4; command++) {
            Rig r = new Rig(false);
            r.step(10020, true, 45, READY, command == 0, command == 1, command == 2, command == 3);
            expect(!r.turret.needsMagnetSample(), "Driver override permanently cancels magnet startup");
            r.step(10030, false, 45);
            r.step(10040, true, 45, READY, true, false, false, false);
            expect(!r.turret.needsMagnetSample(), "Auto toggle cannot re-arm a cancelled startup");
            near(r.turret.angleDegrees(), (command == 1 ? 20 : 40) / TICKS_PER_DEGREE,
                    "Sensor edge cannot overwrite a driver override");
        }

        Rig r = new Rig(false);
        r.capture();
        near(r.step(10020, true, Double.NaN, BAD_READ, false, false, false, false), 0,
                "Bad odometry pauses the initial goal movement");
        near(r.step(10020, true, 45), 0, "First healthy sample still waits");
        near(r.step(10020, true, 45), 0.3, "Second healthy sample resumes the initial 0.3 movement");
        expect(!r.turret.needsMagnetSample(), "Odometry recovery never re-arms magnet reads");

        JackbotsTeleOpv3.TurretTracking heldButtons = new JackbotsTeleOpv3.TurretTracking();
        heldButtons.onStart(10000, 0, true, true, false);
        near(heldButtons.update(10000, 0.02, READY, 45, true, true, false, false, false, SETTINGS), 0.1,
                "Buttons held through START do not cancel startup");
    }

    private static void searchFailures() {
        Rig r = new Rig(false);
        int overLimit = 10000 + (int) Math.round(191 * TICKS_PER_DEGREE);
        near(r.step(overLimit, false, 45), 0, "Missing magnet cannot drive beyond the travel limit");
        expect(r.turret.state().contains("FAULT") && !r.turret.needsMagnetSample(), "Travel failure stops sensor use");
        r.step(overLimit + 20, true, 45);
        expect(r.turret.state().contains("FAULT"), "A later detection cannot clear the travel fault");

        r = new Rig(false);
        r.now = 15;
        near(r.step(10020, false, 45), 0, "Magnet search times out");
        expect(r.turret.state().contains("timed out") && !r.turret.needsMagnetSample(), "Timeout stops further reads");

        r = new Rig(false);
        for (int i = 0; i < 70; i++) r.step(10000, false, 45);
        expect(r.turret.state().contains("No turret movement"), "Homing still detects a jam");
        expect(!r.turret.needsMagnetSample(), "Jam ends startup sensor use");

        r = new Rig(false);
        r.step(10000, false, 45);
        r.now += 0.2;
        near(r.step(9800, true, 45), 0, "Wrong encoder direction stops homing rather than accepting the magnet");
        expect(r.turret.state().contains("direction") && !r.turret.needsMagnetSample(), "Direction fault remains latched");
    }

    public static void main(String[] args) {
        near(JackbotsTeleOpv3.TURRET_MAGNET_ANGLE_DEGREES, MAGNET_ANGLE, "Restore the previous magnet calibration");
        directionalEdges();
        startsOnMagnet();
        singleUseAndFirstGoalMove();
        interruptions();
        searchFailures();
        System.out.println("Passed " + checks + " v3 magnet startup checks.");
    }
}
