package org.firstinspires.ftc.teamcode;

/** Clockwise turret bearings from straight ahead. Keep encoder travel continuous for motion checks. */
final class TurretAngle {
    private static final int TICKS_PER_TURN = 8192 * 90 / 24;
    static final double TICKS_PER_DEGREE = TICKS_PER_TURN / 360.0;

    private int referenceTicks, previousTicks;
    private long ticks;
    private double referenceDegrees = Double.NaN;

    /** A bearing is in [0, 360). Nonfinite inputs remain invalid. */
    static double wrap(double degrees) {
        double result = degrees % 360.0;
        if (result < 0) result += 360.0;
        return result == 0.0 || result == 360.0 ? 0.0 : result;
    }

    /** Shortest signed turn to the target. An exact half turn goes clockwise. */
    static double error(double target, double actual) {
        double turn = wrap(target - actual);
        return turn > 180.0 ? turn - 360.0 : turn;
    }

    void reset(int rawTicks, double degrees) {
        referenceTicks = previousTicks = rawTicks;
        ticks = 0;
        referenceDegrees = wrap(degrees);
    }

    void sample(int rawTicks) {
        // Subtract as ints before accumulating so a signed Hub counter rollover is a small step.
        ticks += rawTicks - previousTicks;
        previousTicks = rawTicks;
    }

    int referenceTicks() { return referenceTicks; }
    double referenceDegrees() { return referenceDegrees; }
    long ticks() { return ticks; }

    double degrees() {
        return wrap(referenceDegrees + (ticks % TICKS_PER_TURN) / TICKS_PER_DEGREE);
    }
}
