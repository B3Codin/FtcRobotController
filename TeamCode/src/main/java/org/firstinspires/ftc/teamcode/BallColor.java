package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

/** Ball colors and thresholds used by both alliance TeleOps and ColorSenseTest. */
enum BallColor {
    RED, BLUE, YELLOW, UNKNOWN;

    // RGBTest uses a 500–2500 us PWM range: red is 1100 us and blue is 1700 us.
    double indicatorPosition(double fallbackPosition) {
        if (this == RED) return 0.30;
        if (this == BLUE) return 0.60;
        return fallbackPosition;
    }

    // RGB thresholds use the peak-scaled 0-255 values shown in telemetry, NOT raw counts.
    // Each reading is scaled so its strongest channel is 255; channel ratios are preserved.
    private static final int RED_MIN_RED = 200;
    private static final int RED_MAX_GREEN = 80;
    private static final int RED_MAX_BLUE = 80;
    private static final int BLUE_MIN_BLUE = 200;
    private static final int BLUE_MAX_RED = 50;
    private static final int BLUE_MAX_GREEN = 50;
    private static final int YELLOW_MIN_RED = 180;
    private static final int YELLOW_MIN_GREEN = 180;
    private static final int YELLOW_MAX_BLUE = 100;

    // HSV hue is ONE angle, 0-360 degrees, separate from the three RGB channel values.
    // Choose the nearest target hue when a strict RGB threshold does not match.
    static final float RED_HUE = 0;
    static final float YELLOW_HUE = 60;
    static final float BLUE_HUE = 240;
    private static final float MAX_HUE_ERROR = 45; // Farther away => UNKNOWN.

    static BallColor classify(boolean detected, int red, int green, int blue, float[] hsv) {
        if (!detected) return UNKNOWN;
        BallColor match = classifyRgb(red, green, blue);
        if (match != UNKNOWN) return match;
        Color.RGBToHSV(red, green, blue, hsv);
        return closestHue(hsv[0]);
    }

    static BallColor classifyRgb(int red, int green, int blue) {
        if (blue >= BLUE_MIN_BLUE && red <= BLUE_MAX_RED && green <= BLUE_MAX_GREEN) return BLUE;
        if (red >= RED_MIN_RED && green <= RED_MAX_GREEN && blue <= RED_MAX_BLUE) return RED;
        if (red >= YELLOW_MIN_RED && green >= YELLOW_MIN_GREEN && blue <= YELLOW_MAX_BLUE) return YELLOW;
        return UNKNOWN;
    }

    static BallColor closestHue(float hue) {
        float bestError = hueDistance(hue, RED_HUE);
        BallColor best = RED;
        float yellowError = hueDistance(hue, YELLOW_HUE);
        if (yellowError < bestError) {
            bestError = yellowError;
            best = YELLOW;
        }
        float blueError = hueDistance(hue, BLUE_HUE);
        if (blueError < bestError) {
            bestError = blueError;
            best = BLUE;
        }
        return bestError <= MAX_HUE_ERROR ? best : UNKNOWN;
    }

    static float hueDistance(float first, float second) {
        float difference = Math.abs(first - second) % 360;
        return Math.min(difference, 360 - difference);
    }
}
