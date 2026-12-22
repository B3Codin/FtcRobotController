package org.firstinspires.ftc.teamcode;

/** Distance calibration and gamepad2 button sequences without robot hardware. */
public final class FlywheelSpeedTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-8,
                message + ": expected " + expected + ", got " + actual);
    }

    private static final class Rig {
        final FlywheelSpeed.TeleopControl control;
        double manual = -1875;

        Rig() { this(false, false, false); }

        Rig(boolean up, boolean down, boolean toggle) {
            control = new FlywheelSpeed.TeleopControl(up, down, toggle);
        }

        double step(boolean up, boolean down, boolean toggle, double automaticRpm) {
            double target = control.update(up, down, toggle, automaticRpm, manual);
            manual = control.manualTargetRpm;
            return target;
        }
    }

    private static void calibration() {
        near(FlywheelSpeed.frontAutoTargetRpm(), -1150, "Automatic front RPM matches calibration");
        near(FlywheelSpeed.backTargetRpm(433, -1494, 1433, -1494), -1724.188,
                "One-meter range uses millimeters squared");
        near(FlywheelSpeed.backTargetRpm(3241, -1500, 2241, -1500), -1724.188,
                "Same range to the back goal uses the same equation");
        double base = FlywheelSpeed.BACK_BASE_RPM;
        double coefficient = FlywheelSpeed.BACK_DISTANCE_SQUARED_COEFFICIENT;
        double trim = FlywheelSpeed.BACK_TRIM_RPM;
        double front = FlywheelSpeed.FRONT_AUTO_TARGET_RPM;
        try {
            FlywheelSpeed.BACK_BASE_RPM = 1500;
            FlywheelSpeed.BACK_DISTANCE_SQUARED_COEFFICIENT = 0.0002;
            FlywheelSpeed.BACK_TRIM_RPM = 100;
            near(FlywheelSpeed.backTargetRpm(0, 0, 1000, 0), -1800, "Live coefficients and trim apply together");
            near(FlywheelSpeed.backTargetRpm(0, 0, 10000, 0), -4000, "Long range respects the geared limit");
            FlywheelSpeed.BACK_TRIM_RPM = -10000;
            near(FlywheelSpeed.backTargetRpm(0, 0, 0, 0), 0, "Negative trim cannot reverse firing direction");
            FlywheelSpeed.BACK_TRIM_RPM = 0;
            for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(invalid, 0, 1000, 0)), "Invalid X blocks auto RPM");
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(0, invalid, 1000, 0)), "Invalid Y blocks auto RPM");
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(0, 0, invalid, 0)), "Invalid goal blocks auto RPM");
                FlywheelSpeed.BACK_TRIM_RPM = invalid;
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(0, 0, 1000, 0)), "Invalid trim blocks auto RPM");
                FlywheelSpeed.BACK_TRIM_RPM = 0;
            }
            for (double invalid : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
                FlywheelSpeed.BACK_BASE_RPM = invalid;
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(0, 0, 1000, 0)), "Invalid base blocks auto RPM");
                FlywheelSpeed.BACK_BASE_RPM = 1500;
                FlywheelSpeed.BACK_DISTANCE_SQUARED_COEFFICIENT = invalid;
                expect(Double.isNaN(FlywheelSpeed.backTargetRpm(0, 0, 1000, 0)), "Invalid coefficient blocks auto RPM");
                FlywheelSpeed.BACK_DISTANCE_SQUARED_COEFFICIENT = 0.0002;
            }
            FlywheelSpeed.FRONT_AUTO_TARGET_RPM = -4000;
            near(FlywheelSpeed.frontAutoTargetRpm(), -4000, "Front target accepts the geared limit");
            near(FlywheelSpeed.validFrontTargetRpm(0), 0, "Manual front target can be off");
            expect(FlywheelSpeed.isValidShotRpm(-4000), "Fixed shots can use the full geared speed");
            expect(!FlywheelSpeed.isValidShotRpm(0), "Fixed shots require nonzero speed");
            for (double invalid : new double[] {1, -4001, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                FlywheelSpeed.FRONT_AUTO_TARGET_RPM = invalid;
                expect(Double.isNaN(FlywheelSpeed.frontAutoTargetRpm()), "Invalid front target blocks auto RPM");
                expect(!FlywheelSpeed.isValidShotRpm(invalid), "Invalid fixed shot target is rejected");
            }
        } finally {
            FlywheelSpeed.BACK_BASE_RPM = base;
            FlywheelSpeed.BACK_DISTANCE_SQUARED_COEFFICIENT = coefficient;
            FlywheelSpeed.BACK_TRIM_RPM = trim;
            FlywheelSpeed.FRONT_AUTO_TARGET_RPM = front;
        }
    }

    private static void buttonSequences() {
        Rig rig = new Rig();
        near(rig.step(false, false, false, -2000), -2000, "Starts in auto mode");
        near(rig.step(true, false, false, -2000), -2100, "Up adds 100 RPM of firing speed");
        near(rig.step(true, false, false, -2200), -2300, "Holding Up does not repeat; trim follows distance");
        rig.step(false, false, false, -2200);
        near(rig.step(false, true, false, -2200), -2200, "Down removes 100 RPM of firing speed");
        near(rig.step(false, true, false, -2200), -2200, "Holding Down does not repeat");
        rig.step(false, false, false, -2200);
        near(rig.step(true, true, false, -2200), -2200, "Opposing arrows cancel");
        rig.step(false, false, false, -2200);
        near(rig.step(false, false, true, -2200), -2200, "Disabling auto captures current target");
        expect(!rig.control.automatic, "Y disables auto");
        near(rig.step(false, false, true, -3000), -2200, "Held Y and robot movement keep manual target fixed");
        near(rig.step(true, false, false, -3000), -2300, "Up adjusts manual target");
        rig.step(false, false, false, -3000);
        near(rig.step(false, true, false, -3000), -2200, "Down adjusts manual target");
        near(rig.step(false, false, true, -3000), -3000, "Y re-enables distance equation");
        expect(rig.control.automatic, "Auto restored");

        rig = new Rig(true, true, true);
        near(rig.step(true, true, true, -2000), -2000, "Buttons held at START do not trigger actions");
        rig.step(false, false, false, -2000);
        near(rig.step(true, false, false, -2000), -2100, "Release and repress enables first adjustment");
        near(rig.step(false, false, true, -2000), -2100, "Manual capture includes trim");
        rig.step(false, false, false, -3000);
        near(rig.step(false, false, true, -3000), -3100, "Auto trim survives mode changes");
    }

    private static void boundsAndUnavailableOdometry() {
        Rig rig = new Rig();
        near(rig.step(true, false, false, -3950), -4000, "Up cannot exceed 4000 RPM");
        rig.step(false, false, false, -3950);
        near(rig.step(true, false, false, -3950), -4000, "Extra Up does not accumulate hidden trim at limit");
        rig.step(false, false, false, -3950);
        near(rig.step(false, true, false, -3950), -3900, "One Down responds immediately after saturation");
        rig.step(false, false, true, -3950);
        rig.manual = -5000;
        near(rig.step(false, false, false, -3950), -4000, "Manual Panels speed respects the geared limit");

        rig = new Rig();
        near(rig.step(false, true, false, -50), 0, "Down reaches zero without reversing");
        rig.step(false, false, false, -50);
        near(rig.step(true, false, false, -50), -100, "Up restarts in the firing direction");
        expect(Double.isNaN(rig.step(false, false, false, Double.NaN)), "Unavailable odometry blocks automatic output");
        near(rig.step(false, false, true, Double.NaN), -1875, "Manual mode remains usable without odometry");
        rig.manual = -2500;
        near(rig.step(false, false, false, Double.NaN), -2500, "Manual Panels target stays adjustable");
        near(rig.step(true, false, false, Double.NaN), -2600, "Manual arrows work without odometry");
        near(rig.step(false, false, true, -2000), -2050, "Recovered auto mode restores its earlier trim");
    }

    public static void main(String[] args) {
        calibration();
        buttonSequences();
        boundsAndUnavailableOdometry();
        System.out.println("Passed " + checks + " flywheel equation and gamepad2 checks.");
    }
}
