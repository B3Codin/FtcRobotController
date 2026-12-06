package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Check units, axis signs and heading rotation used by aiming and the TeleOp handoff. */
public final class AutoBackOdometryTest {
    private static final PoseFactory DEGREES = PoseFactory.degrees();
    private static int checks;

    private static void close(double actual, double expected, String message) {
        checks++;
        if (!Double.isFinite(actual) || Math.abs(actual - expected) > 1e-6) {
            throw new AssertionError(message + ": expected " + expected + ", got " + actual);
        }
    }

    private static Pose checkPose(double xIn, double yIn, double headingDegrees,
                                  double xMm, double yMm, double aimHeadingDegrees) {
        Pose converted = AutoBack.toOdometryPose(DEGREES.of(xIn, yIn, headingDegrees));
        close(converted.x(), xMm, "Aim X (mm)");
        close(converted.y(), yMm, "Aim Y (mm)");
        // Pedro stores headings in [0, 360); compare physically equivalent angles.
        close(AngleUnit.normalizeDegrees(Math.toDegrees(converted.heading()) - aimHeadingDegrees),
                0, "Aim heading error (deg)");
        return converted;
    }

    public static void main(String[] args) {
        checkPose(59.7, 131.8, 270, 3347.72, -1516.38, 180);
        // One inch along each Pedro axis must become 25.4 mm on the correct aim axis.
        checkPose(60.7, 131.8, 270, 3347.72, -1541.78, 180);
        checkPose(59.7, 132.8, 270, 3373.12, -1516.38, 180);
        checkPose(0, 0, 0, 0, 0, -90);
        checkPose(0, 0, 90, 0, 0, 0);
        checkPose(0, 0, 360, 0, 0, -90);

        Pose firstShot = checkPose(59.7, 120.77, 270, 3067.558, -1516.38, -180);
        Pose secondShot = checkPose(59.7311, 120.3437, 270, 3056.72998, -1517.16994, -180);
        for (Pose shot : new Pose[] {firstShot, secondShot}) {
            JackbotsTeleOpv3.TurretTarget target = new JackbotsTeleOpv3.TurretTarget(
                    shot.x(), shot.y(), shot.heading());
            close(target.goal.xMm, 2241, "Back shooting position selects the back goal X");
            close(target.goal.yMm, -1500, "Back shooting position selects the back goal Y");
            checks++;
            if (!Double.isFinite(target.idealTheta) || Math.abs(target.idealTheta) > 5) {
                throw new AssertionError("Back goal should be nearly straight ahead at both shots");
            }
        }
        System.out.println("Passed " + checks + " AutoBack odometry/aim checks.");
    }
}
