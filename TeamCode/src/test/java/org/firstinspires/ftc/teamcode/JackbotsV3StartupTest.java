package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.BAD_READ;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.READY;

/** Encoder-only startup zero, initial goal movement, and driver overrides. */
public final class JackbotsV3StartupTest {
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360.0;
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

        Rig() {
            turret.onStart(10000, 0, false, false);
        }

        double step(int ticks, double target) {
            return step(ticks, target, READY, false, false, false, false);
        }

        double step(int ticks, double target, JackbotsTeleOpv3.OdometryHealth health,
                    boolean toggle, boolean zero, boolean left, boolean right) {
            now += 0.02;
            return turret.update(ticks, now, health, target, toggle, zero, left, right, SETTINGS);
        }
    }

    private static void firstGoalMove() {
        for (int sign : new int[] {-1, 1}) {
            Rig r = new Rig();
            near(r.turret.angleDegrees(), 0, "START sets current encoder position to zero immediately");
            double angle = 0;
            boolean reachedGoal = false;
            int ticks = 10000;
            for (int i = 0; i < 200; i++) {
                ticks = 10000 + (int) Math.round(angle * TICKS_PER_DEGREE);
                double power = r.step(ticks, sign * 45);
                near(r.turret.angleDegrees(), (ticks - 10000) / TICKS_PER_DEGREE,
                        "Movement uses the encoder reference captured at START");
                if (power == 0) {
                    expect(Math.abs(r.turret.angleDegrees() - sign * 45) <= 2, "Initial movement stops within aim tolerance");
                    reachedGoal = true;
                    break;
                }
                near(power, sign * 0.3, "Initial goal movement uses 0.3 in either direction");
                angle += power * 180 * 0.02;
            }
            expect(reachedGoal, "Initial movement reaches its goal");
            r.turret.onStart(0, r.now, false, false);
            near(r.turret.angleDegrees(), (ticks - 10000) / TICKS_PER_DEGREE,
                    "Repeated START cannot recapture the reference");
            r.step(ticks, sign * 90);
            expect(!"STARTUP_GOAL".equals(r.turret.controller.phase), "Later aim uses the normal controller");
            r.step(ticks, sign * 90, READY, false, true, false, false);
            near(r.turret.angleDegrees(), 0, "D-pad Down still sets a manual zero");
            r.step(ticks + 20, sign * 90);
            near(r.turret.angleDegrees(), 20 / TICKS_PER_DEGREE, "Movement uses the new manual zero");
        }
    }

    private static void interruptions() {
        for (int command = 0; command < 4; command++) {
            Rig r = new Rig();
            r.step(10020, 45, READY, command == 0, command == 1, command == 2, command == 3);
            expect(!"STARTUP_GOAL".equals(r.turret.controller.phase), "Driver override cancels initial movement");
            r.step(10030, 45);
            r.step(10040, 45, READY, true, false, false, false);
            expect(!"STARTUP_GOAL".equals(r.turret.controller.phase), "Auto toggle resumes normal aiming");
            near(r.turret.angleDegrees(), (command == 1 ? 20 : 40) / TICKS_PER_DEGREE,
                    "Only a manual zero changes the reference");
        }

        Rig r = new Rig();
        near(r.step(10000, Double.NaN, BAD_READ, false, false, false, false), 0,
                "Bad odometry pauses the initial goal movement");
        near(r.step(10000, 45), 0, "First healthy sample still waits");
        near(r.step(10000, 45), 0.3, "Second healthy sample resumes the initial 0.3 movement");

        JackbotsTeleOpv3.TurretTracking heldButtons = new JackbotsTeleOpv3.TurretTracking();
        heldButtons.onStart(10000, 0, true, true);
        near(heldButtons.update(10000, 0.02, READY, 45, true, true, false, false, SETTINGS), 0.3,
                "Buttons held through START do not cancel initial movement");
    }

    public static void main(String[] args) {
        firstGoalMove();
        interruptions();
        System.out.println("Passed " + checks + " v3 startup checks.");
    }
}
