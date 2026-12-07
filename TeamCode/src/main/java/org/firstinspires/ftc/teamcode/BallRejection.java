package org.firstinspires.ftc.teamcode;

/** Each new sighting starts a minimum outtake, which continues while the ball is visible. */
final class BallRejection {
    private static final double MIN_OUTTAKE_SECONDS = 0.5;
    private double outtakeUntil = Double.NEGATIVE_INFINITY;
    private boolean previouslyDetected;

    double rollerPower(boolean opponentDetected, double now, double driverPower, double outtakePower) {
        if (opponentDetected && !previouslyDetected) {
            outtakeUntil = now + MIN_OUTTAKE_SECONDS;
        }
        previouslyDetected = opponentDetected;
        return opponentDetected || now < outtakeUntil ? outtakePower : driverPower;
    }
}
