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
        final double reference;
        double now;

        Rig(double reference) {
            this.reference = reference;
            turret.onStart(12345, true, reference, false);
        }

        double step(double angle, double target, JackbotsTeleOpv3.OdometryHealth health,
                    boolean toggle, boolean left, boolean right) {
            now += 0.02;
            int ticks = 12345 + (int) Math.round((angle - reference) * TICKS_PER_DEGREE);
            return turret.update(ticks, now, health, target, toggle, left, right, SETTINGS);
        }

        double track(double angle, double target) {
            return step(angle, target, READY, false, false, false);
        }

        void healthy(String context) {
            expect(!turret.state().contains("FAULT"), context + ": " + turret.state());
        }
    }

    private static void odometryRecovery() {
        for (boolean firstUpdate : new boolean[] {true, false}) {
            for (int badSamples : new int[] {1, 20, 150}) {
                Rig r = new Rig(40);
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

        Rig r = new Rig(40);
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

        r = new Rig(40);
        r.step(40, 60, BAD_READ, false, false, false);
        expect(r.step(40, 60, BAD_READ, false, true, false) < 0, "Manual override works during a read pause");
        expect(r.track(40, 60) == 0, "Releasing manual control leaves auto off");
    }

    private static void rearRecovery() {
        for (int sign : new int[] {-1, 1}) {
            // The saved runs crossed the rear seam at approximately 135 and 141 degrees.
            Rig r = new Rig(sign * 135);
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
                expect(Math.abs(angle) <= 180, "Return stays within physical travel");
            }
            expect(crossedFront && Math.abs(angle + sign * 158) <= 2.75,
                    "Turret reaches opposite-side target through the front");

            r = new Rig(sign * 135);
            r.track(sign * 135, sign * 176);
            expect(r.track(sign * 135, sign * 160) * sign > 0, "Same-side target resumes as soon as it clears the band");

            r = new Rig(sign * 135);
            r.track(sign * 135, sign * 176);
            r.step(sign * 135, -sign * 158, READY, true, false, false);
            for (int i = 0; i < 30; i++) expect(r.track(sign * 135, -sign * 158) == 0, "Auto-off cancels rear recovery");
        }
    }

    private static void faultsRemainLatched() {
        Rig r = new Rig(40);
        expect(r.step(40, 60, UNAVAILABLE, false, false, false) == 0, "Device faults stop movement");
        expect(r.track(40, 60) == 0 && r.turret.state().contains("FAULT"), "Device faults require deliberate retry");

        r = new Rig(40);
        r.track(40, Double.NaN);
        expect(r.track(40, 60) == 0 && r.turret.state().contains("FAULT"), "Invalid READY target stays faulted");

        r = new Rig(40);
        for (int i = 0; i < 75; i++) r.track(40, 60);
        expect(r.turret.state().contains("No turret movement"), "A real jam still faults");
        r.step(40, 60, BAD_READ, false, false, false);
        for (int i = 0; i < 20; i++) expect(r.track(40, -160) == 0, "Read recovery and seam changes cannot clear a jam");

        for (int sign : new int[] {-1, 1}) {
            r = new Rig(0);
            r.track(0, sign * 30);
            r.now += 0.2;
            expect(r.track(-sign * 2, sign * 30) == 0 && r.turret.state().contains("direction"),
                    "Sustained wrong encoder direction remains protected");
            expect(r.track(0, sign * 30) == 0, "Direction fault cannot auto-retry");

            r = new Rig(sign * 179);
            expect(r.step(sign * 181, 0, READY, false, sign < 0, sign > 0) == 0, "Outward travel blocked");
            expect(r.step(sign * 181, 0, READY, false, sign > 0, sign < 0) * sign < 0, "Inward manual recovery allowed");
        }
    }

    public static void main(String[] args) {
        if (args.length == 0 || args[0].equals("odometry")) odometryRecovery();
        if (args.length == 0 || args[0].equals("rear")) rearRecovery();
        if (args.length == 0 || args[0].equals("faults")) faultsRemainLatched();
        System.out.println("Passed " + checks + " v3 turret recovery checks.");
    }
}
