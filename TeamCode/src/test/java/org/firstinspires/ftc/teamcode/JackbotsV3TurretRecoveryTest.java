package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.BAD_READ;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.READY;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv3.OdometryHealth.UNAVAILABLE;

/** Standalone regression checks for recovery after fast chassis motion and interrupted reads. */
public final class JackbotsV3TurretRecoveryTest {
    private static int checks;
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360.0;
    private static final TurretAimController.Settings SETTINGS = new TurretAimController.Settings(
            JackbotsTeleOpv3.SmoothTurretController.DEFAULT_P, 0,
            JackbotsTeleOpv3.SmoothTurretController.DEFAULT_D, 0.08, 0,
            JackbotsTeleOpv3.SmoothTurretController.DEFAULT_MAX_POWER, 0.2, 1, 360, 2);

    private static void expect(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }

    private static final class Rig {
        final JackbotsTeleOpv3.TurretTracking turret = new JackbotsTeleOpv3.TurretTracking();
        double now = -0.02;

        Rig() {
            turret.onStart(12345, 0, false, false, false);
            // Recovery scenarios start after an explicit driver zero has bypassed homing.
            turret.update(12345, 0, READY, 0, false, true, false, false, false, SETTINGS);
        }

        double step(double angle, double target, JackbotsTeleOpv3.OdometryHealth health,
                    boolean toggle, boolean left, boolean right) {
            now += 0.02;
            int ticks = 12345 + (int) Math.round(angle * TICKS_PER_DEGREE);
            return turret.update(ticks, now, health, target, toggle, false, left, right, false, SETTINGS);
        }

        double track(double angle, double target) {
            return step(angle, target, READY, false, false, false);
        }

        void healthy(String context) {
            expect(!turret.state().contains("FAULT"), context + ": " + turret.state());
        }
    }

    private static void startupAndZeroing() {
        JackbotsTeleOpv3.TurretTracking turret = new JackbotsTeleOpv3.TurretTracking();
        turret.onStart(12345, 0, true, false, false);
        expect(turret.angleDegrees() == 0, "START captures zero rather than the goal bearing");
        expect(turret.update(12345, 0, READY, 45, true, true, false, false, false, SETTINGS) == 0,
                "D-pad Down bypasses magnet homing with a manual zero");
        expect(turret.update(12345, 0.02, READY, 45, true, true, false, false, false, SETTINGS) > 0,
                "Held buttons do not toggle or re-zero; auto aims from the manual zero");
        int movedTicks = 12345 + (int) Math.round(10 * TICKS_PER_DEGREE);
        turret.update(movedTicks, 0.04, READY, 45, true, true, false, false, false, SETTINGS);
        expect(Math.abs(turret.angleDegrees() - 10) < 0.01, "Held zero does not recapture the reference");
        turret.onStart(movedTicks, 0.04, false, false, false);
        expect(Math.abs(turret.angleDegrees() - 10) < 0.01, "Repeated START cannot change the reference");

        turret.update(movedTicks, 0.06, READY, 45, false, false, false, false, false, SETTINGS);
        expect(turret.update(movedTicks, 0.08, READY, 45, false, true, false, false, false, SETTINGS) == 0,
                "D-pad Down stops power for the reset sample");
        expect(turret.angleDegrees() == 0 && turret.controller.getVelocity() == 0,
                "Reset zeroes both angle and old velocity history");
        expect(turret.update(movedTicks, 0.10, READY, 45, false, true, false, false, false, SETTINGS) > 0,
                "Auto aim resumes from the new zero");
        turret.update(movedTicks + 853, 0.12, READY, 45, false, true, false, false, false, SETTINGS);
        expect(Math.abs(turret.angleDegrees() - 10) < 0.01, "Encoder movement uses the new zero while held");

        turret.update(movedTicks, 0.14, READY, 45, false, false, true, false, false, SETTINGS);
        expect(turret.update(movedTicks, 0.16, READY, 45, false, false, false, false, false, SETTINGS) == 0,
                "Manual input leaves auto off");
        turret.update(movedTicks, 0.18, READY, 45, false, true, false, false, false, SETTINGS);
        expect(turret.update(movedTicks, 0.20, READY, 45, false, false, false, false, false, SETTINGS) > 0,
                "D-pad Down restarts auto after manual control");

        turret.update(movedTicks, 0.22, UNAVAILABLE, 45, false, false, false, false, false, SETTINGS);
        expect(turret.state().contains("FAULT"), "Unavailable odometry still faults");
        turret.update(movedTicks, 0.24, BAD_READ, Double.NaN, false, true, false, false, false, SETTINGS);
        expect(turret.angleDegrees() == 0 && !turret.state().contains("FAULT"),
                "Explicit zero clears the previous fault without requiring a goal bearing");
        expect(turret.update(movedTicks, 0.26, BAD_READ, Double.NaN, false, false, false, false, false, SETTINGS) == 0,
                "Reset does not bypass bad-read protection");
        expect(turret.update(movedTicks, 0.28, READY, 45, false, false, false, false, false, SETTINGS) == 0,
                "First healthy sample still waits after reset");
        expect(turret.update(movedTicks, 0.30, READY, 45, false, false, false, false, false, SETTINGS) > 0,
                "Second healthy sample resumes reset auto aim");
    }

    private static void odometryRecovery() {
        for (boolean firstUpdate : new boolean[] {true, false}) {
            for (int badSamples : new int[] {1, 20, 150}) {
                Rig r = new Rig();
                if (!firstUpdate) expect(r.track(40, 60) > 0, "Aim starts before interrupted read");
                for (int i = 0; i < badSamples; i++) {
                    expect(r.step(40, Double.NaN, BAD_READ, false, false, false) == 0,
                            "Bad data never commands motion");
                    r.healthy("Read interruption remains recoverable");
                }
                // Recovery is based on fresh readings, even if the loop itself was delayed.
                r.now += 0.4;
                expect(r.track(40, 60) == 0, "First good sample still waits");
                r.now += 1.1;
                expect(r.track(40, 60) > 0, "Second good sample resumes without manual re-aim");
                expect(Math.abs(r.turret.angleDegrees() - 40) < 0.01, "Recovery preserves START reference");
                r.healthy("No false stall after a long read interruption");
            }
        }

        Rig r = new Rig();
        r.step(40, 60, BAD_READ, false, false, false);
        r.track(40, 60);
        r.step(40, 60, BAD_READ, false, false, false);
        expect(r.track(40, 60) == 0, "Another bad read restarts confirmation");
        expect(r.track(40, 60) > 0, "Consecutive good samples recover");

        r.step(40, 60, BAD_READ, false, false, false);
        r.step(40, 60, BAD_READ, true, false, false); // Explicitly turn auto off.
        expect(r.track(40, 60) == 0, "Recovery respects auto-off");
        expect(r.track(40, 60) == 0, "Good readings cannot re-enable auto");
        expect(r.step(40, 60, BAD_READ, true, false, false) == 0, "Re-enabling on a bad read waits");
        expect(r.track(40, 60) == 0, "Re-enabled aim also requires two fresh readings");
        expect(r.track(40, 60) > 0, "Re-enabled aim recovers");

        r = new Rig();
        r.step(40, 60, BAD_READ, false, false, false);
        expect(r.step(40, 60, BAD_READ, false, true, false) < 0, "Manual override works during a read pause");
        expect(r.track(40, 60) == 0, "Releasing manual control leaves auto off");
    }

    private static void rearRecovery() {
        for (int sign : new int[] {-1, 1}) {
            // The saved runs crossed the rear seam at approximately 135 and 141 degrees.
            Rig r = new Rig();
            expect(r.track(sign * 135, sign * 172) * sign > 0, "Aim follows before the rear seam");
            expect(r.track(sign * 135, -sign * 179.9) == 0, "Seam crossing cuts power immediately");
            for (int i = 0; i < 80; i++) {
                expect(r.track(sign * 135, (i % 2 == 0 ? sign : -sign) * 176) == 0,
                        "Rear-boundary noise cannot start a full sweep");
                r.healthy("Waiting at the seam does not cause a stall");
            }
            for (int i = 0; i < 10; i++) {
                expect(r.track(sign * 135, -sign * 158) == 0, "Opposite-side target must clear the rear band briefly");
            }
            // A new visit to the rear band must reset that wait.
            expect(r.track(sign * 135, -sign * 174) == 0, "Rear-band re-entry restarts the wait");
            for (int i = 0; i < 10; i++) {
                expect(r.track(sign * 135, -sign * 158) == 0, "No premature recovery after rear-band re-entry");
            }
            double power = 0;
            for (int i = 0; i < 6; i++) power = r.track(sign * 135, -sign * 158);
            expect(power * sign < 0, "Opposite-side goal resumes inward automatically");

            // Use an ideal actuator to verify the allowed route, without wrapping the encoder.
            double angle = sign * 135;
            boolean crossedFront = false;
            for (int i = 0; i < 1500; i++) {
                power = r.track(angle, -sign * 158);
                r.healthy("Automatic return remains active");
                expect(!r.turret.state().equals("REAR_TRAVEL_PAUSE"), "Large remaining error cannot re-pause the return");
                expect(Math.abs(power) <= SETTINGS.maxPower, "Return respects configured power cap");
                angle += power * 180 * 0.02;
                crossedFront |= angle * sign <= 0;
                expect(Math.abs(angle) <= 190, "Return stays within physical travel");
            }
            expect(crossedFront && Math.abs(angle + sign * 158) <= 2.75,
                    "Turret reaches opposite-side target through the front");

            r = new Rig();
            r.track(sign * 135, sign * 176);
            expect(r.track(sign * 135, sign * 160) * sign > 0, "Same-side target resumes as soon as it clears the band");

            r = new Rig();
            r.track(sign * 135, sign * 176);
            r.step(sign * 135, -sign * 158, READY, true, false, false);
            for (int i = 0; i < 30; i++) expect(r.track(sign * 135, -sign * 158) == 0, "Auto-off cancels rear recovery");
        }
    }

    private static void faultsRemainLatched() {
        Rig r = new Rig();
        expect(r.step(40, 60, UNAVAILABLE, false, false, false) == 0, "Device faults stop movement");
        expect(r.track(40, 60) == 0 && r.turret.state().contains("FAULT"), "Device faults require deliberate retry");

        r = new Rig();
        r.track(40, Double.NaN);
        expect(r.track(40, 60) == 0 && r.turret.state().contains("FAULT"), "Invalid READY target stays faulted");

        r = new Rig();
        for (int i = 0; i < 75; i++) r.track(40, 60);
        expect(r.turret.state().contains("No turret movement"), "A real jam still faults");
        r.step(40, 60, BAD_READ, false, false, false);
        for (int i = 0; i < 20; i++) expect(r.track(40, -160) == 0, "Read recovery and seam changes cannot clear a jam");

        for (int sign : new int[] {-1, 1}) {
            r = new Rig();
            r.track(0, sign * 30);
            r.now += 0.2;
            expect(r.track(-sign * 2, sign * 30) == 0 && r.turret.state().contains("direction"),
                    "Sustained wrong encoder direction remains protected");
            expect(r.track(0, sign * 30) == 0, "Direction fault cannot auto-retry");

            r = new Rig();
            expect(r.step(sign * 191, 0, READY, false, sign < 0, sign > 0) == 0, "Outward travel blocked");
            expect(r.step(sign * 191, 0, READY, false, sign > 0, sign < 0) * sign < 0, "Inward manual recovery allowed");
        }
    }

    private static void travelLimits() {
        for (int sign : new int[] {-1, 1}) {
            for (double magnitude : new double[] {180, 185, 189.9, 190, 191}) {
                JackbotsTeleOpv3.SmoothTurretController controller = new JackbotsTeleOpv3.SmoothTurretController();
                double angle = sign * magnitude;
                long ticks = Math.round(angle * TICKS_PER_DEGREE);
                double outward = controller.update(angle, ticks, 0, sign > 0, sign < 0,
                        SETTINGS, false, READY, 0);
                expect(magnitude < 190 ? outward * sign > 0 : outward == 0,
                        "Outward motion is allowed below 190 degrees and blocked at/beyond it: " + angle);
                double inward = controller.update(angle, ticks, 0.02, sign < 0, sign > 0,
                        SETTINGS, false, READY, 0);
                expect(inward * sign < 0, "Inward recovery is allowed at " + angle + " degrees");
            }
        }
    }

    public static void main(String[] args) {
        if (args.length == 0 || args[0].equals("limits")) travelLimits();
        if (args.length == 0 || args[0].equals("zero")) startupAndZeroing();
        if (args.length == 0 || args[0].equals("odometry")) odometryRecovery();
        if (args.length == 0 || args[0].equals("rear")) rearRecovery();
        if (args.length == 0 || args[0].equals("faults")) faultsRemainLatched();
        System.out.println("Passed " + checks + " v3 turret recovery checks.");
    }
}
