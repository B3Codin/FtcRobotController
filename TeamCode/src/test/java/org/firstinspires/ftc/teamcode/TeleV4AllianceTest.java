package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Shared +90 degree driver offsets and red-goal geometry in the symmetric alliance-relative frame. */
public final class TeleV4AllianceTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) <= 1e-8,
                message + ": expected " + expected + ", got " + actual);
    }

    private static void driverFrames() {
        for (double heading : new double[] {-179, -90, 0, 37, 90, 179}) {
            Pose2D pose = new Pose2D(DistanceUnit.MM, 2200, -1000, AngleUnit.DEGREES, heading);
            TeleRedV4.DriverHeading red = new TeleRedV4.DriverHeading();
            TeleBlueV4.DriverHeading blue = new TeleBlueV4.DriverHeading();
            near(red.radians(pose), Math.toRadians(heading + 90), "Red starts with +90 degree driver offset");
            near(blue.radians(pose), Math.toRadians(heading + 90), "Blue starts with +90 degree driver offset");
            double redAim = new TeleRedV4.TurretTarget(2200, -1000, pose.getHeading(AngleUnit.RADIANS)).idealTheta;
            double blueAim = new TeleBlueV4.TurretTarget(2200, -1000, pose.getHeading(AngleUnit.RADIANS)).idealTheta;
            red.reset(pose);
            blue.reset(pose);
            near(red.radians(pose), 0, "A resets the red driver heading to zero");
            near(blue.radians(pose), 0, "A resets the blue driver heading to zero");
            near(pose.getHeading(AngleUnit.DEGREES), heading, "Driver reset preserves odometry heading");
            near(pose.getX(DistanceUnit.MM), 2200, "Driver reset preserves X");
            near(pose.getY(DistanceUnit.MM), -1000, "Driver reset preserves Y");
            near(new TeleRedV4.TurretTarget(pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                    pose.getHeading(AngleUnit.RADIANS)).idealTheta, redAim, "Driver reset preserves red aim");
            near(new TeleBlueV4.TurretTarget(pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                    pose.getHeading(AngleUnit.RADIANS)).idealTheta, blueAim, "Driver reset preserves blue aim");
            Pose2D turned = new Pose2D(DistanceUnit.MM, 2200, -1000, AngleUnit.DEGREES, heading + 15);
            near(Math.sin(red.radians(turned)), Math.sin(Math.toRadians(15)), "Red follows rotation after reset");
            near(Math.sin(blue.radians(turned)), Math.sin(Math.toRadians(15)), "Blue follows rotation after reset");
            red.reset(turned);
            blue.reset(turned);
            near(red.radians(turned), 0, "Each A press establishes a fresh red driver zero");
            near(blue.radians(turned), 0, "Each A press establishes a fresh blue driver zero");
        }
    }

    private static void allianceTargets() {
        for (double x : new double[] {198, 1828.999, 1829, 1829.001, 2200, 1829, 198}) {
            boolean back = x > 1829;
            for (double y : new double[] {-217.4, -1000, -2100}) {
                for (double heading : new double[] {-179, -90, 0, 42, 90, 179}) {
                    double radians = Math.toRadians(heading);
                    TeleRedV4.TurretTarget red = new TeleRedV4.TurretTarget(x, y, radians);
                    TeleBlueV4.TurretTarget blue = new TeleBlueV4.TurretTarget(x, y, radians);
                    JackbotsTeleOpv3.TurretTarget original = new JackbotsTeleOpv3.TurretTarget(x, y, radians);
                    near(red.goal.xMm, back ? 2241 : 1433, "Red selects the red goal X");
                    near(red.goal.yMm, back ? -1500 : -1494, "Red selects the red goal Y");
                    near(red.idealTheta, original.idealTheta, "Red keeps V3 aiming geometry");
                    near(blue.goal.xMm, back ? 2241 : 1433, "Blue uses the same red goal X in its rotated frame");
                    near(blue.goal.yMm, back ? -1500 : -1494, "Blue uses the same red goal Y in its rotated frame");
                    near(blue.idealTheta, red.idealTheta, "Matching alliance-relative poses give matching turret aim");
                    near(blue.pivotX, original.pivotX, "Blue preserves turret pivot X geometry");
                    near(blue.pivotY, original.pivotY, "Blue preserves turret pivot Y geometry");
                    double ray = radians - Math.toRadians(blue.idealTheta);
                    double dx = blue.goal.xMm - blue.pivotX;
                    double dy = blue.goal.yMm - blue.pivotY;
                    near(Math.cos(ray) * dy - Math.sin(ray) * dx, 0, "Blue aim ray passes through its selected goal");
                    expect(Math.cos(ray) * dx + Math.sin(ray) * dy > 0, "Blue aim points toward the goal");
                }
            }
        }
        expect(Double.isNaN(new TeleBlueV4.TurretTarget(2289, -1500, 0).idealTheta),
                "Coincident back-goal pivot in the blue frame does not produce an aim direction");
    }

    private static void opponentBalls() {
        float[] hsv = new float[3];
        BallColor red = BallColor.classify(true, 255, 63, 42, hsv);
        BallColor blue = BallColor.classify(true, 29, 35, 255, hsv);
        expect(red == TeleBlueV4.OPPONENT_COLOR && blue == TeleRedV4.OPPONENT_COLOR,
                "Each TeleOp rejects the opposing color");
        expect(BallColor.classify(true, 255, 235, 15, hsv) == BallColor.YELLOW,
                "Yellow is accepted on both alliances");
        expect(BallColor.classify(false, 255, 0, 0, hsv) == BallColor.UNKNOWN,
                "Weak signals do not trigger rejection even after scaling");
        expect(BallColor.closestHue(345) == BallColor.RED && BallColor.closestHue(215) == BallColor.BLUE,
                "Hue fallback recognizes red wraparound and blue");
        expect(BallColor.closestHue(125) == BallColor.UNKNOWN, "Unmatched hue stays unknown");

        BallRejection rejection = new BallRejection();
        near(rejection.rollerPower(false, 0, -1, 0.5), -1, "Normal intake while clear");
        near(rejection.rollerPower(true, 1, -1, 0.5), 0.5, "Reverse on the first opponent sample");
        near(rejection.rollerPower(false, 1.1, -1, 0.5), -1, "Early clearance immediately restores intake");
        near(rejection.rollerPower(true, 2, 0, 0.5), 0.5, "A new ball starts a fresh outtake even from idle");
        near(rejection.rollerPower(true, 2.499, -1, 0.5), 0.5, "Reject through the collection window");
        near(rejection.rollerPower(true, 2.5, -1, 0.5), 0, "At half a second stop without pulling the ball in");
        near(rejection.rollerPower(true, 10, -1, 0.5), 0, "Persistent color cannot restart the timer");
        near(rejection.rollerPower(true, 11, 0.5, 0.5), 0.5, "Held manual outtake remains available");
        near(rejection.rollerPower(false, 12, 0, 0.5), 0, "Clearing restores the current driver command");
        near(rejection.rollerPower(true, 13, -1, 0.5), 0.5, "Clearance rearms rejection after timeout");
    }

    public static void main(String[] args) {
        driverFrames();
        allianceTargets();
        opponentBalls();
        System.out.println("Passed " + checks + " V4 alliance checks.");
    }
}
