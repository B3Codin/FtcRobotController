package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Driver-station layout and observation of Pedro's existing endpoint timeout. */
final class AutoTelemetry {
    private AutoTelemetry() { }

    static void position(Telemetry telemetry, Pose poseMm, boolean timedOut) {
        telemetry.addLine("----------ROBOT-POSITION----------");
        telemetry.addData("X, Y, H (mm)", "(%.1f, %.1f, %.1f)",
                poseMm.x(), poseMm.y(), Math.toDegrees(poseMm.heading()));
        telemetry.addData("Timeout", timedOut);
    }

    static void turret(Telemetry telemetry, AutoTurret turret, boolean timedOut) {
        telemetry.addLine("----------TURRET-----------");
        telemetry.addData("Actual / target (deg)", "%s / %s",
                formatValue(turret.angleDegrees()), formatValue(turret.targetDegrees()));
        telemetry.addData("Error (deg)", formatValue(turret.errorDegrees()));
        telemetry.addData("Timeout", timedOut);
    }

    static void report(Telemetry telemetry, Pose poseMm, boolean positionTimedOut,
                       AutoTurret turret, boolean turretTimedOut,
                       double frontRpmError, double backRpmError, boolean flywheelTimedOut) {
        telemetry.clearAll();
        position(telemetry, poseMm, positionTimedOut);
        telemetry.addLine("");
        turret(telemetry, turret, turretTimedOut);
        telemetry.addLine("");
        telemetry.addLine("----------FLYWHEEL----------");
        telemetry.addData("Front error (RPM)", formatValue(frontRpmError));
        telemetry.addData("Back error (RPM)", formatValue(backRpmError));
        telemetry.addData("Timeout", flywheelTimedOut);
        telemetry.update();
    }

    private static String formatValue(double value) {
        return Double.isFinite(value) ? String.format(java.util.Locale.US, "%.2f", value) : "N/A";
    }

    /** Latch a real busy-to-finished timeout, not elapsed time after successful arrival. */
    static final class PathTimeout {
        private Path lastPath;
        private boolean timedOut;

        void observePath(Follower follower) {
            Path path = follower.currentPath();
            if (path != null && path != lastPath) {
                lastPath = path;
                timedOut = false;
            }
        }

        void updateFollower(Follower follower) {
            observePath(follower);
            Algorithm algorithm = follower.algorithm();
            boolean wasBusy = lastPath != null && (follower.following() || follower.holding())
                    && algorithm.isBusy();
            follower.update();
            if (wasBusy && !algorithm.isBusy() && algorithm instanceof Foresight) {
                Foresight foresight = (Foresight) algorithm;
                boolean settled = foresight.headingCondition() && foresight.translationalCondition()
                        && foresight.velocityCondition();
                timedOut |= foresight.timeoutCondition() && !settled;
            }
        }

        boolean timedOut() { return timedOut; }
    }
}
