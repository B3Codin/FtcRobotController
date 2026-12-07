package org.firstinspires.ftc.teamcode;

/** One automatic outtake per uninterrupted sighting of an opponent ball. */
final class BallRejection {
    private static final double MAX_OUTTAKE_SECONDS = 0.5;
    private double firstSeen = Double.NaN;

    double rollerPower(boolean opponentDetected, double now, double driverPower, double outtakePower) {
        if (!opponentDetected) {
            firstSeen = Double.NaN;
            return driverPower;
        }
        if (Double.isNaN(firstSeen)) firstSeen = now;
        if (now - firstSeen < MAX_OUTTAKE_SECONDS) return outtakePower;

        // Block inward power while that ball is still present. Manual outtake stays available.
        return Math.max(0.0, driverPower);
    }
}
