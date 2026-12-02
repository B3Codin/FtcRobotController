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

    private static void headingResets() {
        for (double x : new double[] {198, 1829, 2200}) {
            for (double heading : new double[] {-179, -37, 0, 90, 179}) {
                Pose2D original = new Pose2D(DistanceUnit.METER, x / 1000, -0.5,
                        AngleUnit.DEGREES, heading);
                Pose2D reset = JackbotsTeleOpv3.withZeroHeading(original);
                near(reset.getX(DistanceUnit.MM), x, 1e-9, "Heading reset preserves X");
                near(reset.getY(DistanceUnit.MM), -500, 1e-9, "Heading reset preserves Y");
                near(reset.getHeading(AngleUnit.DEGREES), 0, 0, "Heading reset sets zero degrees");
                JackbotsTeleOpv3.TurretTarget after = target(reset.getX(DistanceUnit.MM),
                        reset.getY(DistanceUnit.MM), reset.getHeading(AngleUnit.DEGREES));
                expect(after.goal == target(x, -500, heading).goal, "Heading reset preserves selected field goal");
                near(after.idealTheta, target(x, -500, 0).idealTheta, 1e-9, "Aim uses the reset heading");
                Pose2D repeated = JackbotsTeleOpv3.withZeroHeading(reset);
                near(repeated.getX(DistanceUnit.MM), x, 1e-9, "Repeated reset preserves X");
                near(repeated.getY(DistanceUnit.MM), -500, 1e-9, "Repeated reset preserves Y");
            }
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
        turret.onStart(12345, 0, false, false, false);
        turret.update(12345, 0, JackbotsTeleOpv3.OdometryHealth.READY, 0,
                false, true, false, false, false, settings);
        for (int i = 0; i < 1000; i++) {
            // Cross to the back half, then return to the front without toggling or re-zeroing.
            double desired = target(i < 50 || i >= 500 ? 1800 : 1850, -1000, 0).idealTheta;
            int ticks = 12345 + (int) Math.round(angle * ticksPerDegree);
            double power = turret.update(ticks, i * 0.02, JackbotsTeleOpv3.OdometryHealth.READY,
                    desired, false, false, false, false, false, settings);
            expect(!turret.state().contains("FAULT"), "Goal changes keep tracking healthy: " + turret.state());
            near(turret.angleDegrees(), angle, 0.006, "Goal change cannot recapture the encoder reference");
            angle += power * 180 * 0.02;
            if (i == 499 || i == 999) near(angle, desired, 2.75, "Controller converges on each selected goal");
        }
    }

    public static void main(String[] args) {
        selectionAndGeometry();
        headingResets();
        controllerFollowsBothGoals();
        System.out.println("Passed " + checks + " v3 goal selection checks.");
    }
}
