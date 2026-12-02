package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Midfield goal selection uses arena X and keeps aiming geometry/reference intact. */
public final class JackbotsV3GoalSelectionTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, double tolerance, String message) {
        expect(Math.abs(actual - expected) <= tolerance,
                message + ": expected " + expected + ", got " + actual);
    }

    private static JackbotsTeleOpv3.TurretTarget target(double x, double y, double headingDegrees) {
        return new JackbotsTeleOpv3.TurretTarget(x, y, Math.toRadians(headingDegrees));
    }

    private static void selectionAndGeometry() {
        for (double x : new double[] {198, 1000, 1828.999, 1829, 1829.001, 2500, 1829, 198}) {
            boolean back = new JackbotsTeleOp.TurretTarget(x, -1000, 0).useGoalTwo;
            for (double y : new double[] {-217.4, -1000, -2100}) {
                for (double heading : new double[] {-181, -90, 0, 42, 179, 181, 540}) {
                    JackbotsTeleOpv3.TurretTarget t = target(x, y, heading);
                    near(t.goal.xMm, back ? 2241 : 1433, 0, "Original midpoint rule selects V3's calibrated goal X");
                    near(t.goal.yMm, back ? -1500 : -1494, 0, "Selection also switches the goal Y");
                    double ray = Math.toRadians(heading - t.idealTheta);
                    double dx = t.goal.xMm - t.pivotX, dy = t.goal.yMm - t.pivotY;
                    near(Math.cos(ray) * dy - Math.sin(ray) * dx, 0, 1e-8, "Aim ray passes through selected goal");
                    expect(Math.cos(ray) * dx + Math.sin(ray) * dy > 0, "Aim ray points toward selected goal");
                    expect(t.idealTheta >= -180 && t.idealTheta < 180, "Angle remains normalized");
                }
            }
        }
        JackbotsTeleOpv3.TurretTarget justPastMiddle = target(1830, -1000, 0);
        expect(justPastMiddle.pivotX < 1829 && justPastMiddle.goal.xMm == 2241,
                "Robot X, not the offset turret pivot, decides when to switch");
        expect(Double.isNaN(target(Double.NaN, -1000, 0).idealTheta), "Invalid field X cannot command aim");
        expect(Double.isNaN(target(2289, -1500, 0).idealTheta), "Coincident back-goal pivot has no aim bearing");
    }

    private static void driverHeadingOffset() {
        for (double x : new double[] {198, 1829, 2200}) {
            for (double heading : new double[] {-179, -37, 0, 90, 179}) {
                Pose2D pose = new Pose2D(DistanceUnit.METER, x / 1000, -0.5,
                        AngleUnit.DEGREES, heading);
                JackbotsTeleOpv3.DriverHeading driver = new JackbotsTeleOpv3.DriverHeading();
                near(driver.radians(pose), Math.toRadians(heading + 90), 1e-9, "Driver frame starts with the red-side offset");
                JackbotsTeleOpv3.TurretTarget before = target(x, -500, heading);
                driver.reset(pose);
                near(driver.radians(pose), 0, 1e-9, "A resets the current driver heading to zero");
                near(pose.getX(DistanceUnit.MM), x, 1e-9, "Driver offset preserves odometry X");
                near(pose.getY(DistanceUnit.MM), -500, 1e-9, "Driver offset preserves odometry Y");
                near(pose.getHeading(AngleUnit.DEGREES), heading, 1e-9, "Driver offset preserves odometry heading");
                JackbotsTeleOpv3.TurretTarget after = target(pose.getX(DistanceUnit.MM),
                        pose.getY(DistanceUnit.MM), pose.getHeading(AngleUnit.DEGREES));
                expect(after.goal == before.goal, "Driver offset preserves selected field goal");
                near(after.idealTheta, before.idealTheta, 1e-9, "Driver offset preserves turret aim angle");
                driver.reset(pose);
                near(driver.radians(pose), 0, 1e-9, "Repeated A presses at the same pose remain zero");
                Pose2D turned = new Pose2D(DistanceUnit.MM, x, -500, AngleUnit.DEGREES, heading + 15);
                double relativeHeading = driver.radians(turned);
                near(Math.cos(relativeHeading), Math.cos(Math.toRadians(15)), 1e-9,
                        "Subsequent rotation is relative to the captured heading, including angle wrap");
                near(Math.sin(relativeHeading), Math.sin(Math.toRadians(15)), 1e-9,
                        "Driver heading follows rotation instead of staying pinned at zero");
                driver.reset(turned);
                near(driver.radians(turned), 0, 1e-9, "A at a new orientation establishes a new driver zero");
            }
        }

        JackbotsTeleOpv3.DriverHeading driver = new JackbotsTeleOpv3.DriverHeading();
        // Robot heading, robot-forward component, robot-right component for forward stick.
        for (double[] direction : new double[][] {{0, 0, 1}, {90, -1, 0}, {-90, 1, 0}, {180, 0, -1}}) {
            Pose2D pose = new Pose2D(DistanceUnit.MM, 198, -217.4, AngleUnit.DEGREES, direction[0]);
            double driveHeading = driver.radians(pose);
            near(Math.cos(driveHeading), direction[1], 1e-9, "Red forward stick has correct robot-forward component");
            near(Math.sin(driveHeading), direction[2], 1e-9, "Red forward stick points field-right at every robot heading");
        }
    }

    private static void controllerFollowsBothGoals() {
        JackbotsTeleOpv3.TurretTracking turret = new JackbotsTeleOpv3.TurretTracking();
        TurretAimController.Settings settings = new TurretAimController.Settings(
                JackbotsTeleOpv3.SmoothTurretController.DEFAULT_P, 0,
                JackbotsTeleOpv3.SmoothTurretController.DEFAULT_D, 0.08, 0,
                JackbotsTeleOpv3.SmoothTurretController.DEFAULT_MAX_POWER, 0.2, 1, 360, 2);
        double angle = 0;
        double ticksPerDegree = 8192.0 * 3.75 / 360;
        turret.onStart(12345, 0, false, false);
        for (int i = 0; i < 1000; i++) {
            // Cross to the back half, then return to the front without toggling or re-zeroing.
            double desired = target(i < 50 || i >= 500 ? 1800 : 1850, -1000, 0).idealTheta;
            int ticks = 12345 + (int) Math.round(angle * ticksPerDegree);
            double power = turret.update(ticks, i * 0.02, JackbotsTeleOpv3.OdometryHealth.READY,
                    desired, false, false, false, false, settings);
            expect(!turret.state().contains("FAULT"), "Goal changes keep tracking healthy: " + turret.state());
            near(turret.angleDegrees(), angle, 0.006, "Goal change cannot recapture the encoder reference");
            angle += power * 180 * 0.02;
            if (i == 499 || i == 999) near(angle, desired, 2.75, "Controller converges on each selected goal");
        }
    }

    public static void main(String[] args) {
        selectionAndGeometry();
        driverHeadingOffset();
        controllerFollowsBothGoals();
        System.out.println("Passed " + checks + " v3 goal selection checks.");
    }
}
