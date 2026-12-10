package org.firstinspires.ftc.teamcode;

/** Each new sighting starts a minimum outtake, which continues while the ball is visible. */
final class BallRejection {
    private static final double MIN_OUTTAKE_SECONDS = 0.5;
    private double outtakeUntil = Double.NEGATIVE_INFINITY;
    private boolean previouslyDetected;

    static boolean shouldReject(BallColor color) {
        // Neither alliance can collect nectar right now.
        return color == BallColor.RED || color == BallColor.BLUE;
    }

    double rollerPower(boolean rejectedBallDetected, double now, double driverPower, double outtakePower) {
        if (rejectedBallDetected && !previouslyDetected) {
            outtakeUntil = now + MIN_OUTTAKE_SECONDS;
        }
        previouslyDetected = rejectedBallDetected;
        return rejectedBallDetected || now < outtakeUntil ? outtakePower : driverPower;
    }
}
