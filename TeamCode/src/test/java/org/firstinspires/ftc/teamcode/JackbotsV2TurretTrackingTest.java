package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv2.OdometryHealth.BAD_READ;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv2.OdometryHealth.READY;
import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv2.OdometryHealth.UNAVAILABLE;

/** Standalone checks of v2's real field geometry, START reference, and controller integration. */
public final class JackbotsV2TurretTrackingTest {
    private static int checks;
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360.0;
    private static final double START_TARGET = target(198, -217.4, 0).idealTheta;
    private static final TurretAimController.Settings SETTINGS =
            new TurretAimController.Settings(JackbotsTeleOpv2.SmoothTurretController.DEFAULT_P, 0,
                    JackbotsTeleOpv2.SmoothTurretController.DEFAULT_D, 0.08,
                    JackbotsTeleOpv2.DEFAULT_TURRET_MIN_SPEED,
                    JackbotsTeleOpv2.SmoothTurretController.DEFAULT_MAX_POWER, 0.2, 1, 360, 2);

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, double tolerance, String message) {
        expect(Math.abs(actual - expected) <= tolerance,
                message + ": expected " + expected + ", got " + actual);
    }

    private static JackbotsTeleOpv2.TurretTarget target(double x, double y, double headingDegrees) {
        return new JackbotsTeleOpv2.TurretTarget(x, y, Math.toRadians(headingDegrees),
                JackbotsTeleOpv2.FieldGoal.activeGoal);
    }

    private static final class Rig {
        final JackbotsTeleOpv2.TurretTracking turret = new JackbotsTeleOpv2.TurretTracking();
        final int referenceTicks = 12345;
        final double referenceAngle;
        TurretAimController.Settings settings = SETTINGS;
        double now;

        Rig() { this(START_TARGET, true, false); }

        Rig(double angle, boolean ready, boolean upHeld) {
            referenceAngle = angle;
            turret.onStart(referenceTicks, ready, angle, upHeld);
        }

        double step(double angle, double desired, boolean ready, boolean up, boolean lt, boolean rt) {
            return step(angle, desired, ready ? READY : BAD_READ, up, lt, rt);
        }

        double step(double angle, double desired, JackbotsTeleOpv2.OdometryHealth health,
                    boolean up, boolean lt, boolean rt) {
            now += 0.02;
            int ticks = referenceTicks + (int) Math.round((angle - referenceAngle) * TICKS_PER_DEGREE);
            return turret.update(ticks, now, health, desired, up, lt, rt, settings);
        }

        double track(double angle, double desired) {
            return step(angle, desired, true, false, false, false);
        }
    }

    private static void geometry() {
        JackbotsTeleOpv2.TurretTarget start = target(198, -217.4, 0);
        near(start.pivotX, 150, 1e-9, "Starting pivot is 48 mm behind odometry X");
        near(start.pivotY, -217.4, 1e-9, "No lateral offset at heading zero");
        near(start.idealTheta, Math.toDegrees(Math.atan2(1276.6, 1283)), 1e-9,
                "Starting aim uses the specified arena goal");
        near(target(481, -1494, 0).idealTheta, 0, 1e-9, "Goal straight ahead");
        near(target(481, -2494, 0).idealTheta, -45, 1e-9, "Goal on robot's left");
        near(target(481, -494, 0).idealTheta, 45, 1e-9, "Goal on robot's right");
        expect(target(700, -217.4, 0).idealTheta > START_TARGET, "Forward translation increases right aim");
        expect(target(198, -700, 0).idealTheta < START_TARGET, "Right translation decreases right aim");

        JackbotsTeleOpv2.TurretTarget rotated = target(433, -446, 90);
        near(rotated.pivotX, 433, 1e-9, "Quarter-turn pivot X");
        near(rotated.pivotY, -494, 1e-9, "Pivot rotates with the chassis");
        near(rotated.idealTheta, 135, 1e-9, "CCW chassis turn needs clockwise compensation");
        near(target(2433, -542, -90).idealTheta, 45, 1e-9, "Combined translation and clockwise turn");

        // Check the commanded ray geometrically against the fixed arena point across the field.
        for (double x : new double[] {198, 800, 1828.999, 1829, 1829.001, 2500}) {
            for (double y : new double[] {-217.4, -1000, -2100}) {
                for (double h : new double[] {-181, -90, 0, 42, 179, 181, 540}) {
                    JackbotsTeleOpv2.TurretTarget t = target(x, y, h);
                    double ray = Math.toRadians(h - t.idealTheta);
                    double dx = 1433 - t.pivotX, dy = -1494 - t.pivotY;
                    near(Math.cos(ray) * dy - Math.sin(ray) * dx, 0, 1e-8,
                            "Aim ray passes through red center");
                    expect(Math.cos(ray) * dx + Math.sin(ray) * dy > 0, "Ray points toward the goal");
                    expect(t.idealTheta >= -180 && t.idealTheta < 180, "Desired angle normalized");
                }
            }
        }
        near(target(1828.999, -1000, 0).idealTheta, target(1829.001, -1000, 0).idealTheta,
                0.001, "No goal switch at old X boundary");
        near(target(500, -500, -179).idealTheta, target(500, -500, 181).idealTheta,
                1e-9, "Equivalent wrapped chassis headings give same aim");
        expect(Double.isNaN(target(1481, -1494, 0).idealTheta), "Coincident pivot and goal invalid");
        expect(Double.isNaN(target(Double.NaN, 0, 0).idealTheta), "NaN position invalid");
        expect(Double.isNaN(target(0, Double.POSITIVE_INFINITY, 0).idealTheta), "Infinite position invalid");
        expect(Double.isNaN(target(0, 0, Double.NaN).idealTheta), "Invalid heading invalidates aim");

        JackbotsTeleOpv2.FieldCoordinates frame = new JackbotsTeleOpv2.FieldCoordinates();
        double before = target(frame.x(800), frame.y(-500), 37).idealTheta;
        frame.resetLocalXY(800, -500);
        near(target(frame.x(0), frame.y(0), 37).idealTheta, before, 1e-9, "A reset preserves aim");
        near(target(frame.x(250), frame.y(-100), -20).idealTheta,
                target(1050, -600, -20).idealTheta, 1e-9, "Driving after reset retains arena coordinates");
        frame.resetLocalXY(250, -100);
        near(frame.x(0), 1050, 1e-9, "Repeated reset retains arena X");
        near(frame.y(0), -600, 1e-9, "Repeated reset retains arena Y");
    }

    private static void startup() {
        JackbotsTeleOpv2.TurretTracking init = new JackbotsTeleOpv2.TurretTracking();
        expect(init.update(999, 0, READY, START_TARGET, true, true, true, SETTINGS) == 0,
                "INIT never commands turret power");
        expect(Double.isNaN(init.angleDegrees()), "INIT has no fabricated reference");
        init.onStart(43210, true, START_TARGET, false);
        expect(init.update(43210, 0.02, READY, START_TARGET, false, false, false, SETTINGS) == 0,
                "Fresh START sample replaces any INIT encoder reading without moving");
        near(init.angleDegrees(), START_TARGET, 1e-9, "Goal-aligned startup is not straight zero");

        Rig r = new Rig();
        expect(r.track(START_TARGET, START_TARGET) == 0, "Aligned startup commands zero power");
        expect(r.track(START_TARGET, START_TARGET + 20) > 0, "Changed target starts clockwise tracking");
        expect(r.track(START_TARGET + 20, START_TARGET + 20) == 0, "Arrival stops power");
        near(r.turret.angleDegrees(), START_TARGET + 20, 0.006, "Encoder conversion preserves START offset");
        r.turret.onStart(0, true, -90, false);
        near(r.turret.angleDegrees(), START_TARGET + 20, 0.006, "Second START call cannot recapture reference");

        r = new Rig(START_TARGET, true, true);
        expect(r.step(START_TARGET, START_TARGET + 20, true, true, false, false) > 0,
                "Up held at START does not disable default tracking");

        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 180, -181}) {
            JackbotsTeleOpv2.TurretTracking failed = new JackbotsTeleOpv2.TurretTracking();
            failed.onStart(12345, true, invalid, false);
            expect(failed.update(12345, 1, READY, START_TARGET, true, false, false, SETTINGS) == 0,
                    "Invalid START target cannot be repaired by toggle");
            expect(failed.state().contains("restart"), "Invalid START displays restart instructions");
        }
        r = new Rig(START_TARGET, false, false);
        expect(r.track(START_TARGET, START_TARGET + 20) == 0, "Late READY does not capture alignment");
        expect(r.step(START_TARGET, START_TARGET + 20, true, true, false, false) == 0,
                "Up cannot bypass failed START capture");
        r.turret.onStart(12345, true, START_TARGET, false);
        expect(r.track(START_TARGET, START_TARGET + 20) == 0, "Failed START requires a new OpMode run");
        expect(r.step(START_TARGET, START_TARGET, true, false, false, true) == 0,
                "Unknown turret reference cannot bypass travel limits through manual control");

        JackbotsTeleOpv2.StartingPose pose = new JackbotsTeleOpv2.StartingPose();
        expect(!pose.shouldApply(true, 0.49), "Startup calibration grace period retained");
        expect(!pose.shouldApply(false, 1), "Pose waits for READY");
        expect(pose.shouldApply(true, 1), "Ready pose can initialize");
        pose.confirm(true, 0, 0, 0);
        expect(!pose.isInitialized(), "Cached zero cannot confirm starting pose");
        pose.confirm(true, 198, -217.4, 0);
        expect(pose.isInitialized() && !pose.shouldApply(true, 2), "Starting pose is applied once");
    }

    private static void controlsAndFaults() {
        Rig r = new Rig();
        r.track(START_TARGET, START_TARGET);
        expect(r.step(START_TARGET, START_TARGET + 20, true, false, true, false) == -0.2,
                "LT overrides tracking with original negative direction");
        expect(r.track(START_TARGET - 1, START_TARGET + 20) == 0, "Manual release keeps auto off");
        double resumedPower = r.step(START_TARGET - 1, START_TARGET + 20, true, true, false, false);
        expect(resumedPower >= 0, "Up may coast first while prior manual motion settles");
        for (int i = 0; i < 12; i++) resumedPower = r.step(START_TARGET - 1, START_TARGET + 20, true, true, false, false);
        expect(resumedPower > 0, "Up resumes automatic aiming after motion settles");
        near(r.turret.angleDegrees(), START_TARGET - 1, 0.006, "Toggle does not recalibrate");
        expect(r.step(START_TARGET, START_TARGET + 20, true, true, false, false) > 0,
                "Held Up does not repeatedly toggle");
        expect(r.step(START_TARGET + 1, START_TARGET + 20, true, false, false, true) == 0.2,
                "RT preserves positive manual direction");
        expect(r.step(START_TARGET + 2, START_TARGET + 20, true, false, true, true) == 0,
                "Both triggers stop and clear fault");
        expect(r.track(START_TARGET + 2, START_TARGET + 20) == 0, "Both-trigger release stays stopped");

        r = new Rig();
        expect(r.track(START_TARGET, Double.NaN) == 0, "Invalid live target stops movement");
        expect(r.track(START_TARGET, START_TARGET + 20) == 0, "Invalid target fault remains latched");

        r = new Rig();
        r.track(START_TARGET, START_TARGET + 20);
        r.now += 1.1;
        expect(r.track(START_TARGET, START_TARGET + 20) == 0, "Frozen encoder stops power");
        expect(r.turret.state().contains("No turret movement"), "Stall is diagnosed");
        r = new Rig();
        r.track(START_TARGET, START_TARGET + 20);
        r.now += 0.2;
        expect(r.track(START_TARGET - 2, START_TARGET + 20) == 0, "Reversed encoder motion stops power");
        expect(r.turret.state().contains("direction"), "Encoder direction fault is diagnosed");

        r = new Rig(179, true, false);
        expect(r.step(181, 0, true, false, false, true) == 0, "Positive outward travel blocked");
        expect(r.turret.angleDegrees() > 180, "Measured angle remains unwrapped beyond +180");
        expect(r.step(181, 0, true, false, true, false) < 0, "Manual recovery inward allowed");
        r = new Rig(-179, true, false);
        expect(r.step(-181, 0, true, false, true, false) == 0, "Negative outward travel blocked");
        expect(r.turret.angleDegrees() < -180, "Measured angle remains unwrapped beyond -180");
        expect(r.step(-181, 0, true, false, false, true) > 0, "Negative-limit recovery allowed");
    }

    private static void rearTravelRecovery() {
        for (int sign : new int[] {-1, 1}) {
            Rig r = new Rig(sign * 134.65, true, false);
            expect(r.track(sign * 134.65, sign * 172.45) * sign > 0, "Turret follows the goal before the seam");
            expect(r.track(sign * 134.65, -sign * 179.89) == 0, "Target wrap immediately cuts turret power");
            expect(r.turret.state().equals("REAR_TRAVEL_PAUSE"), "CSV records the rear pause in either direction");
            expect(r.track(sign * 134.65, -sign * 158.42) == 0, "Opposite-side sweep over 180 degrees stays blocked");
            r.now += 2;
            expect(r.track(sign * 134.65, sign * 172) == 0, "Holding near the seam cannot chatter or latch a stall");
            expect(r.turret.state().equals("REAR_TRAVEL_PAUSE"), "Auto-aim remains armed during the pause");
            expect(r.track(sign * 134.65, sign * 167) * sign > 0, "Turning back automatically resumes tracking");

            r = new Rig(sign * 165, true, false);
            r.track(sign * 165, sign * 174);
            expect(r.track(sign * 165, sign * 176) == 0, "Approaching either rear limit pauses before the wrap");
            r.step(sign * 165, sign * 176, READY, true, false, false);
            expect(r.track(sign * 165, sign * 150) == 0, "Manual auto-off prevents automatic resumption");
            expect(r.step(sign * 165, sign * 150, READY, true, false, false) * sign < 0,
                    "Explicit re-enable permits an inward move from the rear");
        }
    }

    private static void odometryRecovery() {
        double target = START_TARGET + 20;
        for (boolean firstUpdate : new boolean[] {true, false}) {
            Rig r = new Rig();
            if (!firstUpdate) expect(r.track(START_TARGET, target) > 0, "Auto was moving before the bad read");
            expect(r.step(START_TARGET, target, BAD_READ, false, false, false) == 0,
                    "A bad read stops power even on the first update");
            expect(r.turret.state().equals("WAITING_FOR_ODOMETRY"), "Temporary pause is visible in the CSV");
            expect(r.track(START_TARGET, target) == 0, "One READY sample is insufficient");
            expect(r.track(START_TARGET, target) > 0, "Two valid samples resume tracking without a toggle");
        }

        Rig r = new Rig();
        r.track(START_TARGET, target);
        r.step(START_TARGET, target, BAD_READ, false, false, false);
        r.track(START_TARGET, target);
        r.step(START_TARGET, target, BAD_READ, false, false, false);
        expect(r.track(START_TARGET, target) == 0, "A second bad sample resets the consecutive count");
        r.now += 0.25;
        expect(r.track(START_TARGET, target) == 0, "Recovery after the deadline stays stopped");
        expect(r.turret.state().contains("Pinpoint read did not recover"), "Prolonged bad reads latch a fault");
        expect(r.track(START_TARGET, target) == 0, "A latched odometry fault requires an explicit retry");
        r.step(START_TARGET, target, READY, true, false, false);
        r.track(START_TARGET, target);
        expect(r.step(START_TARGET, target, READY, true, false, false) > 0, "D-pad off/on retries after recovery");

        r = new Rig();
        r.track(START_TARGET, target);
        expect(r.step(START_TARGET, target, UNAVAILABLE, false, false, false) == 0,
                "A non-transient odometry status immediately stops tracking");
        expect(r.turret.state().contains("FAULT"), "Recalibration or device faults need manual retry");

        r = new Rig(165, true, false);
        r.track(165, 169);
        r.step(165, 169, BAD_READ, false, false, false);
        r.track(165, -165);
        expect(r.track(165, -165) == 0, "Odometry recovery cannot cause a rear-boundary reversal");
        expect(r.turret.state().equals("REAR_TRAVEL_PAUSE"), "The guard retains the last valid target across the gap");
        expect(r.track(165, 158) < 0, "Returning to a reachable target clears the pause");
    }

    private static void movingRobotSimulation() {
        Rig r = new Rig();
        double angle = START_TARGET;
        for (int i = 0; i < 400; i++) {
            double desired = target(198 + i * 0.8, -217.4 - i * 0.4, i * 0.05).idealTheta;
            double power = r.track(angle, desired);
            expect(!r.turret.state().contains("FAULT"), "Slow combined motion tracks without a fault");
            // Simple ideal actuator model; this checks coordination, not real motor tuning.
            angle += power * 90 * 0.02;
            near(angle, desired, 3.5, "Simulated moving target stays near the alignment band");
        }
    }

    private static void loggedLowPowerStall() {
        // Actual values from tracking-1795888098760-1916185633.csv at the first stall.
        double measured = 59.91443573340064;
        double desired = 50.68894801378326;
        TurretAimController old = new TurretAimController(false, false, false);
        TurretAimController.Settings oldSettings = new TurretAimController.Settings(0.005, 0, 0, 0.08, 0.1, 1, 0.2, 1, 360, 2);
        near(old.update(measured, 0, 0, false, false, false, false, false, oldSettings, true, desired), -0.1261274385980869, 1e-9,
                "Old settings reproduce the logged weak correction");
        for (int i = 1; i < 65; i++) old.update(measured, 0, i * 0.02, false, false, false, false, false, oldSettings, true, desired);
        expect(old.getState().contains("No turret movement"), "Frozen logged encoder latches old stall");

        Rig revised = new Rig(measured, true, false);
        near(revised.track(measured, desired), -0.2, 1e-9,
                "Revised default uses manual-strength power for the logged correction");
        double angle = measured;
        for (int i = 0; i < 500; i++) {
            double power = revised.track(angle, desired);
            // Illustrative breakaway threshold between the old and new powers, not a hardware measurement.
            if (Math.abs(power) >= 0.15) angle += power * 90 * 0.02;
            expect(!revised.turret.state().contains("FAULT"), "Breakaway simulation converges without a stall");
        }
        near(angle, desired, 2.75, "Simulated correction reaches the alignment band");
        expect(revised.track(angle, desired) == 0, "Power floor does not drive an aligned turret");
        // After sitting still, a new target must resume tracking automatically.
        for (int i = 0; i < 100; i++) expect(revised.track(angle, desired) == 0, "Stationary alignment stays stopped");
        expect(revised.track(angle, desired + 20) > 0, "Aiming resumes when the target changes after a pause");
        double peakRestartPower = 0;
        for (int i = 0; i < 9; i++) peakRestartPower = Math.max(peakRestartPower, revised.track(angle, desired + 20));
        expect(peakRestartPower >= 0.2, "A stationary restart receives full breakaway power for a far target");

        Rig jammed = new Rig(measured, true, false);
        for (int i = 0; i < 75; i++) jammed.track(measured, desired);
        expect(jammed.turret.state().contains("No turret movement"), "Revised floor retains real stall protection");
        expect(jammed.track(measured, desired + 30) == 0, "A genuine stall still cannot silently retry");
    }

    public static void main(String[] args) {
        geometry();
        startup();
        controlsAndFaults();
        rearTravelRecovery();
        odometryRecovery();
        movingRobotSimulation();
        loggedLowPowerStall();
        System.out.println("Passed " + checks + " Jackbots v2 tracking checks.");
    }
}
