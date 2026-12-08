package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Automatic RPM calibration, field coordinates, and front/back goal selection. */
public final class RpmTestCalibrationTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, double tolerance, String message) {
        expect(Double.isFinite(actual) && Math.abs(actual - expected) <= tolerance,
                message + ": expected " + expected + ", got " + actual);
    }

    private static void calibrationPoints() {
        // User measurements and independently rounded predictions of the fitted equation.
        double[][] samples = {
                {589.25, -1495.32, -1700, -1677},
                {347.31, -755.67, -1800, -1842},
                {308.08, -368.90, -2000, -1973},
                {374.26, -3343.34, -2300, -2300},
                {637.54, -2431.58, -1800, -1807}
        };
        for (double[] sample : samples) {
            for (double heading : new double[] {0, Math.PI / 2, Math.PI, 3 * Math.PI / 2}) {
                double[] targets = rpmTest.targetRPM(new Pose(sample[0], sample[1], heading));
                near(targets[0], -1150, 0, "Front firing RPM stays fixed at every position and heading");
                near(targets[1], sample[3], 0.5, "Rear RPM matches the fitted prediction");
                near(targets[1], sample[2], 43, "Fit stays within the measured 42 RPM maximum residual");
                // Mirror the front-goal offset onto the back side without changing range.
                Pose backPose = new Pose(2241 + (1433 - sample[0]), -1500 + (sample[1] + 1494), heading);
                double[] backTargets = rpmTest.targetRPM(backPose);
                near(backTargets[0], -1150, 0, "Front flywheel RPM also stays fixed for back-goal shots");
                near(backTargets[1], targets[1], 1e-8, "Equal ranges to either goal give equal rear RPM");
                for (int motor = 0; motor < 2; motor++) {
                    expect(PIDTuning.settingsProblem(PIDTuning.gains(motor), targets[motor], motor) == null,
                            "Calibrated targets are valid for the existing velocity controllers");
                }
            }
        }
    }

    private static void fieldCoordinatesAndGoalBoundary() {
        // Pedro's +Y is field +X; Pedro's +X is field -Y, with inches converted to mm.
        Pose measuredPose = AutoGeometry.robotPoseMm(new Pose(755.67 / 25.4, 347.31 / 25.4, 0));
        near(rpmTest.targetRPM(measuredPose)[1], -1842, 0.5,
                "Actual odometry conversion reaches the calibration frame");

        double left = rpmTest.targetRPM(new Pose(433, -1494, 0))[1];
        double below = rpmTest.targetRPM(new Pose(1433, -2494, Math.PI))[1];
        near(left, below, 1e-8, "Equal distances on different field axes give equal RPM");
        expect(rpmTest.targetRPM(new Pose(1433, -3494, 0))[1] < below,
                "Increasing distance increases the rear firing speed magnitude");
        near(rpmTest.selectedGoal(1829).x(), 1433, 0, "Exactly midfield selects front goal X");
        near(rpmTest.selectedGoal(1829).y(), -1494, 0, "Exactly midfield selects front goal Y");
        near(rpmTest.selectedGoal(1829.001).x(), 2241, 0, "Crossing midfield selects back goal X");
        near(rpmTest.selectedGoal(1829.001).y(), -1500, 0, "Crossing midfield selects back goal Y");
        near(rpmTest.targetRPM(new Pose(3241, -1500, 0))[1], left, 1e-8,
                "Back-goal distance uses the back coordinates rather than the front coordinates");
        for (Pose pose : new Pose[] {
                new Pose(Double.NaN, -1494, 0), new Pose(500, Double.NaN, 0),
                new Pose(Double.POSITIVE_INFINITY, -1494, 0),
                new Pose(500, Double.NEGATIVE_INFINITY, 0)
        }) {
            double[] targets = rpmTest.targetRPM(pose);
            near(targets[0], 0, 0, "Unsupported field position disables the front flywheel");
            near(targets[1], 0, 0, "Unsupported field position disables the rear flywheel");
        }
    }

    private static void manualTargetsCannotOverride() {
        double savedFront = PIDTuning.FRONT_TARGET_RPM;
        double savedBack = PIDTuning.BACK_TARGET_RPM;
        try {
            PIDTuning.FRONT_TARGET_RPM = 300;
            PIDTuning.BACK_TARGET_RPM = 400;
            double[] targets = rpmTest.targetRPM(new Pose(374.26, -3343.34, 0));
            near(targets[0], -1150, 0, "Manual front RPM edits do not affect rpmTest");
            near(targets[1], -2300, 0.5, "Manual rear RPM edits do not affect rpmTest");
            near(PIDTuning.FRONT_TARGET_RPM, 300, 0, "rpmTest preserves the original tuner's front setting");
            near(PIDTuning.BACK_TARGET_RPM, 400, 0, "rpmTest preserves the original tuner's rear setting");
        } finally {
            PIDTuning.FRONT_TARGET_RPM = savedFront;
            PIDTuning.BACK_TARGET_RPM = savedBack;
        }
    }

    public static void main(String[] args) {
        calibrationPoints();
        fieldCoordinatesAndGoalBoundary();
        manualTargetsCannotOverride();
        System.out.println("Passed " + checks + " rpmTest calibration checks.");
    }
}
