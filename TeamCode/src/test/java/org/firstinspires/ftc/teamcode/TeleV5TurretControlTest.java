package org.firstinspires.ftc.teamcode;

import java.io.StringWriter;
import java.util.Arrays;

/** Runs the same operator sequences against both V5 turret implementations. */
public final class TeleV5TurretControlTest {
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360.0;
    private static final int START_TICKS = 12345;
    private static final TurretAimController.Settings SETTINGS =
            new TurretAimController.Settings(0.0075, 0, 0.0015, 0.08, 0, 0.35, 0.2, 0.35, 380, 2);
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-8, message + ": expected " + expected + ", got " + actual);
    }

    private static final class Rig {
        final TeleBlueV5.TurretTracking blue = new TeleBlueV5.TurretTracking();
        final TeleRedV5.TurretTracking red = new TeleRedV5.TurretTracking();
        double target = 45;

        Rig(boolean start, boolean homeHeld, AutoTeleopState saved) {
            if (start) {
                blue.onStart(START_TICKS, 0, false, false, homeHeld, saved);
                red.onStart(START_TICKS, 0, false, false, homeHeld, saved);
            }
        }

        Rig() { this(true, false, null); }

        double step(int deltaTicks, double now, boolean toggle, boolean zero,
                    boolean left, boolean right, boolean home, boolean magnet, boolean odometryReady) {
            double bluePower = blue.update(START_TICKS + deltaTicks, now,
                    odometryReady ? TeleBlueV5.OdometryHealth.READY : TeleBlueV5.OdometryHealth.UNAVAILABLE,
                    target, toggle, zero, left, right, home, magnet, SETTINGS);
            double redPower = red.update(START_TICKS + deltaTicks, now,
                    odometryReady ? TeleRedV5.OdometryHealth.READY : TeleRedV5.OdometryHealth.UNAVAILABLE,
                    target, toggle, zero, left, right, home, magnet, SETTINGS);
            near(redPower, bluePower, "Both alliances command the same turret power");
            expect(red.state().equals(blue.state()), "Both alliances have the same turret state");
            return bluePower;
        }

        double home(int deltaTicks, double now, boolean a, boolean magnet) {
            return step(deltaTicks, now, false, false, false, false, a, magnet, false);
        }

        double aim(int deltaTicks, double now, double target) {
            this.target = target;
            return step(deltaTicks, now, false, false, false, false, false, false, true);
        }

        void angle(double expected) {
            near(blue.angleDegrees(), expected, "Blue reference angle");
            near(red.angleDegrees(), expected, "Red reference angle");
        }
    }

    private static void homingAndReference() {
        Rig rig = new Rig();
        near(rig.home(0, 0, true, false), 0.2, "A starts rightward homing without odometry");
        near(rig.home(100, 0.02, false, false), 0.2, "Releasing A does not cancel homing");
        near(rig.home(200, 0.04, false, true), 0, "First detected magnet stops power immediately");
        rig.angle(12.75);
        expect(rig.blue.state().equals("MAGNET_HOMED"), "Report completed homing");
        near(rig.blue.controller.getVelocity(), 0, "Calibration discards old velocity history");
        near(rig.step(200, 0.06, false, false, false, false, false, false, true), 0,
                "Auto aim remains off after homing");
        near(rig.home(285, 0.08, false, true), 0, "Magnet chatter cannot recalibrate while idle");
        rig.angle(12.75 + 85 / TICKS_PER_DEGREE);
        expect(rig.step(285, 0.10, true, false, false, false, false, true, true) > 0,
                "D-pad Up resumes aiming from the magnet reference");

        rig = new Rig();
        near(rig.home(0, 0, true, true), 0, "Already-detected magnet completes without motion");
        rig.angle(12.75);
        near(rig.home(100, 0.02, true, true), 0, "Held A does not repeatedly reset the reference");
        rig.angle(12.75 + 100 / TICKS_PER_DEGREE);
        near(rig.home(100, 0.04, true, false), 0, "Held A cannot restart after magnet clears");
        rig.home(100, 0.06, false, false);
        near(rig.home(100, 0.08, true, false), 0.2, "Fresh A press can home again");
    }

    private static void operatorOverrides() {
        Rig rig = new Rig();
        expect(rig.step(0, 0, false, false, false, false, false, false, true) > 0,
                "V4 startup goal aiming is preserved");
        near(rig.step(0, 0.02, false, false, true, false, false, false, true), -0.2,
                "LB manually moves left and cancels auto");
        near(rig.step(-100, 0.04, false, false, false, false, false, false, true), 0,
                "Releasing manual control leaves auto off");
        near(rig.step(-100, 0.06, false, false, false, true, false, false, true), 0.2,
                "RB manually moves right");
        near(rig.step(0, 0.08, false, false, true, true, false, false, true), 0,
                "Both bumpers stop the turret");
        rig.home(0, 0.10, true, false);
        near(rig.step(50, 0.12, false, false, true, true, false, false, true), 0,
                "Both bumpers cancel a latched homing move");
        near(rig.home(50, 0.14, false, true), 0, "Cancelled homing ignores later magnet detection");
        rig.angle(50 / TICKS_PER_DEGREE);
        rig.home(50, 0.16, true, false);
        near(rig.step(100, 0.18, false, false, true, false, false, false, true), -0.2,
                "Manual left overrides active homing");
        rig.home(100, 0.20, true, false);
        expect(rig.step(150, 0.22, true, false, false, false, false, false, true) > 0,
                "D-pad Up cancels homing and enables auto aim");
        near(rig.step(150, 0.24, false, true, false, false, false, false, true), 0,
                "D-pad Down stops and resets the reference");
        rig.angle(0);
        expect(rig.step(150, 0.26, false, true, false, false, false, false, true) > 0,
                "D-pad Down restarts auto aim on the next sample");
        rig.step(250, 0.28, false, true, false, false, false, false, true);
        rig.angle(100 / TICKS_PER_DEGREE);
        near(rig.step(250, 0.30, true, false, false, false, false, false, true), 0,
                "D-pad Up toggles auto off");
        near(rig.step(250, 0.32, true, false, false, false, false, false, true), 0,
                "Held D-pad Up does not toggle again");

        rig = new Rig();
        rig.home(0, 0, true, false);
        near(rig.step(100, 0.02, false, true, false, false, true, true, true), 0,
                "Explicit zero wins over homing and magnet detection");
        rig.angle(0);
        expect(rig.step(100, 0.04, false, false, false, false, true, true, true) > 0,
                "Zero cancelled homing and restarted aim");
    }

    private static void startupAndProtection() {
        Rig rig = new Rig(false, false, null);
        near(rig.home(0, 0, true, false), 0, "Homing cannot run before START");
        rig = new Rig(true, true, new AutoTeleopState(200, -200, 0, 25, 1000));
        rig.angle(25);
        rig.home(0, 0, true, false);
        expect(!rig.blue.state().equals("HOMING_RIGHT"), "A held at START requires release and re-press");
        rig.home(0, 0.02, false, false);
        near(rig.home(0, 0.04, true, false), 0.2, "Fresh A clears prior aim fault and homes");

        rig = new Rig();
        rig.home(0, 0, true, false);
        near(rig.home(0, 1.01, true, false), 0, "No encoder progress stops homing");
        expect(rig.blue.state().contains("No turret movement"), "Homing reports a stall");
        near(rig.home(0, 1.03, true, true), 0, "Held A and late magnet cannot clear a stall");
        rig.angle(0);

        rig = new Rig();
        rig.home(0, 0, true, false);
        near(rig.home(-200, 0.2, false, false), 0, "Wrong encoder direction stops homing");
        expect(rig.blue.state().contains("direction"), "Report the encoder direction fault");

        rig = new Rig();
        TeleBlueV5.TURRET_MAGNET_ANGLE_DEGREES = TeleRedV5.TURRET_MAGNET_ANGLE_DEGREES = 348.258;
        near(rig.home(16214, 0, true, false), 0.2, "Homing starts past 190 degrees");
        near(rig.home(30720, 0.5, false, false), 0.2, "Homing continues across zero");
        near(rig.home(30900, 0.6, false, true), 0, "Magnet stops continuous homing");
        rig.angle(348.258);

        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            TeleBlueV5.TURRET_MAGNET_ANGLE_DEGREES = TeleRedV5.TURRET_MAGNET_ANGLE_DEGREES = invalid;
            rig = new Rig();
            near(rig.home(0, 0, true, false), 0, "Invalid calibration never starts motion");
            rig.angle(0);
            expect(rig.blue.state().contains("valid TURRET_MAGNET_ANGLE_DEGREES"), "Explain invalid calibration");
        }
    }

    private static void continuousRotation() {
        for (int direction : new int[] {-1, 1}) {
            Rig rig = new Rig();
            for (int i = 0; i <= 12; i++) {
                int ticks = direction * i * 7680;
                near(rig.step(ticks, i * 0.4, false, false, direction < 0, direction > 0,
                        false, false, false), direction * 0.2, "Manual motion continues through three turns");
                rig.angle((360 + direction * (i % 4) * 90) % 360);
            }

            rig = new Rig();
            near(rig.aim(0, 0, 0), 0, "Finish startup before continuous tracking");
            // Move the target 12 degrees per sample, with feedback one step behind.
            for (int i = 0; i < 90; i++) {
                double target = (360 + direction * ((i + 1) % 30) * 12) % 360;
                double power = rig.aim(direction * i * 1024, (i + 1) * 0.25, target);
                expect(power * direction > 0, "Track through zero and 180 without a pause or reversal");
            }
            near(rig.aim(direction * 90 * 1024, 22.75, 0), 0, "Align after three turns");
            rig.angle(0);
        }

        Rig rig = new Rig(true, false, new AutoTeleopState(0, 0, 0, -366));
        rig.angle(354);
        near(rig.aim(0, 0, 6), 0.3, "Startup takes the short clockwise path across zero");
        near(rig.aim(1024, 0.2, 6), 0, "Stop at 6 degrees after wrapping");
        rig.angle(6);
        near(rig.blue.controller.getVelocity(), 12 / 0.235, "Clockwise velocity across zero");
        near(rig.red.controller.getVelocity(), 12 / 0.235, "Red clockwise velocity across zero");

        rig = new Rig(true, false, new AutoTeleopState(0, 0, 0, 726));
        rig.angle(6);
        near(rig.aim(0, 0, 354), -0.3, "Startup takes the short counterclockwise path across zero");
        near(rig.aim(-1024, 0.2, 354), 0, "Stop after crossing zero counterclockwise");
        rig.angle(354);
        near(rig.blue.controller.getVelocity(), -12 / 0.235, "Counterclockwise velocity across zero");

        rig = new Rig(true, false, new AutoTeleopState(0, 0, 0, 171));
        near(rig.aim(0, 0, 171), 0, "Finish startup before following a moving target");
        expect(rig.aim(0, 0.02, 179) > 0, "Track into the rear sector");
        expect(rig.aim(256, 0.12, 186) > 0, "Continue tracking past the rear");
        near(rig.aim(1280, 0.30, 186), 0, "Align on the far side of 180");
        rig.angle(186);
        near(rig.aim(1280, 0.32, Double.NaN), 0, "Invalid field target stops motion");
        expect(rig.blue.state().contains("FAULT"), "Invalid field target still faults");

        near(new TeleBlueV5.TurretTarget(1481, -1594, 0).idealTheta, 270, "Blue left bearing");
        near(new TeleRedV5.TurretTarget(1481, -1594, 0).idealTheta, 270, "Red left bearing");
        expect(Double.isNaN(new TeleBlueV5.TurretTarget(1481, -1494, 0).idealTheta),
                "A coincident pivot and goal cannot define a bearing");
    }

    private static void diagnostics() {
        StringWriter blueOutput = new StringWriter();
        StringWriter redOutput = new StringWriter();
        TeleBlueV5.CsvLog blue = new TeleBlueV5.CsvLog(blueOutput);
        TeleRedV5.CsvLog red = new TeleRedV5.CsvLog(redOutput);
        Object[] values = new Object[58];
        Arrays.fill(values, 0);
        values[24] = values[25] = values[26] = values[27] = false;
        values[53] = values[54] = values[55] = values[56] = false;
        blue.record(0, "SAMPLE", "IDLE", false, values);
        red.record(0, "SAMPLE", "IDLE", false, values);
        values[54] = true;
        blue.record(0.01, "SAMPLE", "IDLE", false, values);
        red.record(0.01, "SAMPLE", "IDLE", false, values);
        for (String output : new String[] {blueOutput.toString(), redOutput.toString()}) {
            String[] lines = output.split("\n");
            expect(lines.length == 3, "A-button changes log immediately inside the sampling interval");
            for (String line : lines) expect(line.split(",").length == 62, "CSV columns remain aligned");
        }
    }

    public static void main(String[] args) {
        double blueAngle = TeleBlueV5.TURRET_MAGNET_ANGLE_DEGREES;
        double redAngle = TeleRedV5.TURRET_MAGNET_ANGLE_DEGREES;
        try {
            // Exercise a nonzero measured reference independently of the robot's calibration.
            TeleBlueV5.TURRET_MAGNET_ANGLE_DEGREES = TeleRedV5.TURRET_MAGNET_ANGLE_DEGREES = 12.75;
            homingAndReference();
            operatorOverrides();
            continuousRotation();
            startupAndProtection();
            diagnostics();
        } finally {
            TeleBlueV5.TURRET_MAGNET_ANGLE_DEGREES = blueAngle;
            TeleRedV5.TURRET_MAGNET_ANGLE_DEGREES = redAngle;
        }
        System.out.println("Passed " + checks + " V5 turret control checks.");
    }
}
