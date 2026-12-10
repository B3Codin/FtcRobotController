package org.firstinspires.ftc.teamcode;

/** Simulated shot timing: aim and spin-up share one deadline and may finish early together. */
public final class AutoShootTimeoutTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static boolean sample(AutoV1.ShotReadiness shot, double now,
                                  boolean aligned, double front, double back) {
        return shot.update(now, aligned, front, back, -1150, -1875, 75, 100, 0.25);
    }

    private static void earlyReadiness() {
        AutoV1.ShotReadiness shot = new AutoV1.ShotReadiness();
        expect(!sample(shot, 50, true, -1150, -1875), "Scheduling alone cannot start a shot");
        shot.reset(50, 3);
        expect(!sample(shot, 50, false, 0, 0), "Preparation starts with blocker closed");
        expect(!sample(shot, 50.5, false, -1150, -1875), "Flywheel hold starts while aiming");
        expect(!sample(shot, 50.75, false, -1150, -1875), "Ready flywheels alone cannot release early");
        expect(sample(shot, 51, true, -1150, -1875), "Alignment releases immediately after wheels held speed");

        shot.reset(60, 3);
        expect(!sample(shot, 60.1, true, -1150, -1500), "Aligned turret alone cannot release early");
        expect(!sample(shot, 60.5, true, -1150, -1875), "Both wheels must begin a new hold");
        expect(!sample(shot, 60.749, true, -1150, -1875), "Keep the full readiness hold");
        expect(sample(shot, 60.75, true, -1150, -1875), "Both ready release before timeout");
    }

    private static void stalledPreparation() {
        double[][] wheelSamples = {{0, 0}, {-1150, 0}, {0, -1875}, {-1150, -1875}, {Double.NaN, Double.NaN}};
        for (boolean aligned : new boolean[] {false, true}) {
            for (double[] rpm : wheelSamples) {
                if (aligned && rpm[0] == -1150 && rpm[1] == -1875) continue;
                AutoV1.ShotReadiness shot = new AutoV1.ShotReadiness();
                shot.reset(100, 3);
                expect(!sample(shot, 100, aligned, rpm[0], rpm[1]), "Unready shot starts closed");
                expect(!sample(shot, 102.999, aligned, rpm[0], rpm[1]), "Unready shot waits until the deadline");
                expect(sample(shot, 103, aligned, rpm[0], rpm[1]), "Three seconds releases even with aim or spin-up missing");
                expect(sample(shot, 103.1, aligned, rpm[0], rpm[1]), "Delayed scheduler loop also releases");
            }
        }
    }

    private static void deadlineCannotExtend() {
        AutoV1.ShotReadiness shot = new AutoV1.ShotReadiness();
        shot.reset(20, 3);
        expect(!sample(shot, 20.1, false, -1150, -1875), "Spin-up hold may start before alignment");
        expect(!sample(shot, 20.5, false, -1150, -1875), "Completed hold still waits for aim");
        expect(!sample(shot, 22.7, true, -1150, -1500), "A speed dip after late alignment blocks early release");
        expect(!sample(shot, 22.9, true, -1150, -1875), "Recovery starts a fresh speed hold");
        expect(sample(shot, 23, true, -1150, -1875), "Late alignment and speed recovery cannot extend the total deadline");

        shot.reset(80, 3);
        expect(!sample(shot, 80, true, -1150, -1875), "Next shot does not reuse readiness from the previous shot");
        expect(!sample(shot, 82.999, false, 0, 0), "Next shot receives its own full deadline");
        expect(sample(shot, 83, false, 0, 0), "Next deadline also releases after three seconds");
    }

    private static void independentTimeoutFlags() {
        AutoV1.ShotReadiness shot = new AutoV1.ShotReadiness();
        shot.reset(0, 3);
        sample(shot, 1, false, -1150, -1875);
        sample(shot, 1.25, false, -1150, -1875);
        expect(!shot.turretTimedOut() && !shot.flywheelTimedOut(), "Waiting alone is not a timeout");
        expect(sample(shot, 3, false, -1150, -1875), "Turret-only timeout releases the shot");
        expect(shot.turretTimedOut() && !shot.flywheelTimedOut(), "Ready wheels are not blamed for turret timeout");
        sample(shot, 4, true, 0, 0);
        expect(shot.turretTimedOut() && !shot.flywheelTimedOut(), "Flags stay latched while feeding");

        shot.reset(10, 3);
        expect(!shot.turretTimedOut() && !shot.flywheelTimedOut(), "Next shot clears both flags");
        sample(shot, 13, true, -1150, -1500);
        expect(!shot.turretTimedOut() && shot.flywheelTimedOut(), "Aligned turret is not blamed for flywheel timeout");

        shot.reset(20, 3);
        sample(shot, 23, false, 0, 0);
        expect(shot.turretTimedOut() && shot.flywheelTimedOut(), "Both flags report a shared failure");

        shot.reset(30, 3);
        sample(shot, 32.75, false, -1150, -1875);
        expect(sample(shot, 33, true, -1150, -1875), "Both becoming ready exactly at deadline releases");
        expect(!shot.turretTimedOut() && !shot.flywheelTimedOut(), "Ready-at-deadline is not labeled a timeout");

        shot.reset(40, 3);
        sample(shot, 40.5, true, -1150, -1875);
        sample(shot, 40.75, true, -1150, -1875);
        sample(shot, 45, false, 0, 0);
        expect(!shot.turretTimedOut() && !shot.flywheelTimedOut(), "Successful shot cannot time out afterward");
    }

    public static void main(String[] args) {
        for (double timeout : new double[] {AutoNew.SHOOT_TIMEOUT_SECONDS, AutoV1.SHOOT_TIMEOUT_SECONDS,
                AutoV2.SHOOT_TIMEOUT_SECONDS, AutoV3.SHOOT_TIMEOUT_SECONDS,
                AutoV4.SHOOT_TIMEOUT_SECONDS, AutoV5.SHOOT_TIMEOUT_SECONDS}) {
            expect(timeout == 3.0, "Every shooting autonomous mode defaults to three seconds");
        }
        earlyReadiness();
        stalledPreparation();
        deadlineCannotExtend();
        independentTimeoutFlags();
        System.out.println("Passed " + checks + " autonomous shoot timeout checks.");
    }
}
