package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;

/** Shared distance calibration. Edit these coefficients live in Panels under FlywheelSpeed. */
@Configurable
public final class FlywheelSpeed {
    // Five-point fit from rpmTest, measured at approximately 844..2131 mm.
    // Speed magnitude = base + distanceSquaredCoefficient * distanceMm^2 + trim.
    public static volatile double BACK_BASE_RPM = 1561.55;
    public static volatile double BACK_DISTANCE_SQUARED_COEFFICIENT = 0.000162638;
    public static volatile double BACK_TRIM_RPM = 0.0;
    public static volatile double FRONT_AUTO_TARGET_RPM = -1150.0;
    static final double RPM_STEP = 100.0;

    private FlywheelSpeed() { }

    /** Uses robot-center field coordinates in mm and the same goal as turret aiming. */
    static double backTargetRpm(double robotX, double robotY, double goalX, double goalY) {
        double base = BACK_BASE_RPM;
        double coefficient = BACK_DISTANCE_SQUARED_COEFFICIENT;
        double trim = BACK_TRIM_RPM;
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY)
                || !Double.isFinite(goalX) || !Double.isFinite(goalY)
                || !Double.isFinite(base) || base < 0
                || !Double.isFinite(coefficient) || coefficient < 0
                || !Double.isFinite(trim)) return Double.NaN;
        double dx = robotX - goalX;
        double dy = robotY - goalY;
        return firingRpm(base + coefficient * (dx * dx + dy * dy) + trim);
    }

    static double frontAutoTargetRpm() {
        return validFrontTargetRpm(FRONT_AUTO_TARGET_RPM);
    }

    static double validFrontTargetRpm(double rpm) {
        return rpm == 0 || isValidShotRpm(rpm) ? rpm : Double.NaN;
    }

    static boolean isValidShotRpm(double rpm) {
        return rpm < 0 && rpm >= -FlywheelHardware.MAX_RPM;
    }

    /** Keep the firing direction and limit speed at the geared output. */
    private static double firingRpm(double speed) {
        return Double.isFinite(speed) ? -Math.max(0, Math.min(FlywheelHardware.MAX_RPM, speed)) : Double.NaN;
    }

    static final class TeleopControl {
        boolean automatic = true;
        double trimRpm;
        double manualTargetRpm;
        private boolean previousUp, previousDown, previousToggle;

        TeleopControl(boolean upHeld, boolean downHeld, boolean toggleHeld) {
            previousUp = upHeld;
            previousDown = downHeld;
            previousToggle = toggleHeld;
        }

        double update(boolean up, boolean down, boolean toggle,
                      double automaticBaseRpm, double configuredManualRpm) {
            manualTargetRpm = firingRpm(-configuredManualRpm);
            double automaticRpm = firingRpm(-automaticBaseRpm + trimRpm);
            if (toggle && !previousToggle) {
                if (automatic && Double.isFinite(automaticRpm)) manualTargetRpm = automaticRpm;
                automatic = !automatic;
            }
            // Simultaneous arrows cancel. Holding a button never repeats a step.
            double change = up && down ? 0
                    : (up && !previousUp ? RPM_STEP : 0) - (down && !previousDown ? RPM_STEP : 0);
            if (automatic) {
                if (change != 0 && Double.isFinite(automaticRpm)) {
                    automaticRpm = firingRpm(-automaticRpm + change);
                    trimRpm = automaticBaseRpm - automaticRpm;
                }
            } else if (change != 0) {
                manualTargetRpm = firingRpm(-manualTargetRpm + change);
            }
            previousUp = up;
            previousDown = down;
            previousToggle = toggle;
            return automatic ? automaticRpm : manualTargetRpm;
        }
    }
}
