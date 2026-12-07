package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

/** Configure an I2C device of type REV Color Sensor V3 named colorSensor. */
@TeleOp(name = "ColorSenseTest", group = "Test")
public class ColorSenseTest extends LinearOpMode {
    // ---- Change these settings to calibrate for your balls and lighting. ----
    private static final String SENSOR_NAME = "colorSensor";
    private static final float SENSOR_GAIN = 2.0f;
    private static final float MIN_SIGNAL = 0.005f; // Strongest normalized channel, 0-1.
    private static final float MIN_SATURATION = 0.20f; // Reject white/gray, 0-1.

    // ---- End of calibration settings. ----

    @Override
    public void runOpMode() {
        RevColorSensorV3 sensor = hardwareMap.get(RevColorSensorV3.class, SENSOR_NAME);
        sensor.setGain(SENSOR_GAIN);
        float[] hsv = new float[3];

        telemetry.addData("Ready", "REV Color Sensor V3: %s", SENSOR_NAME);
        telemetry.addLine("Set the sensor's physical LED switch on for consistent close-range tests.");
        telemetry.addLine("RGB thresholds and hue targets are in BallColor.java.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            NormalizedRGBA colors = sensor.getNormalizedColors();
            float peak = Math.max(colors.red, Math.max(colors.green, colors.blue));
            int red = scaleChannel(colors.red, peak);
            int green = scaleChannel(colors.green, peak);
            int blue = scaleChannel(colors.blue, peak);
            // Scaling before conversion preserves hue even when the sensor signal is very small.
            Color.RGBToHSV(red, green, blue, hsv);

            BallColor thresholdMatch = BallColor.classifyRgb(red, green, blue);
            BallColor closestHue = BallColor.closestHue(hsv[0]);
            BallColor classification;
            String method;
            if (peak < MIN_SIGNAL || peak <= 0 || hsv[1] < MIN_SATURATION) {
                classification = BallColor.UNKNOWN;
                method = "Too dark or too little saturation";
            } else if (thresholdMatch != BallColor.UNKNOWN) {
                classification = thresholdMatch;
                method = "RGB thresholds";
            } else {
                classification = closestHue;
                method = "Nearest hue within MAX_HUE_ERROR";
            }

            telemetry.addData("Ball color", classification);
            telemetry.addData("Classification method", method);
            telemetry.addData("RGB (0-255, peak-scaled)", "R %d | G %d | B %d", red, green, blue);
            telemetry.addData("Normalized RGB (0-1)", "R %.5f | G %.5f | B %.5f",
                    colors.red, colors.green, colors.blue);
            telemetry.addData("Raw sensor RGB counts", "R %d | G %d | B %d",
                    sensor.red(), sensor.green(), sensor.blue());
            telemetry.addData("Hue (degrees)", "%.1f", hsv[0]);
            telemetry.addData("Saturation (0-1)", "%.3f", hsv[1]);
            telemetry.addData("Brightness (normalized peak)", "%.5f", peak);
            telemetry.addData("RGB threshold match (before signal check)", thresholdMatch);
            telemetry.addData("Closest hue (before signal check)", closestHue);
            telemetry.addData("Hue error: Red / Yellow / Blue", "%.1f / %.1f / %.1f deg",
                    BallColor.hueDistance(hsv[0], BallColor.RED_HUE), BallColor.hueDistance(hsv[0], BallColor.YELLOW_HUE),
                    BallColor.hueDistance(hsv[0], BallColor.BLUE_HUE));
            telemetry.addData("Gain", SENSOR_GAIN);
            telemetry.update();
            sleep(50);
        }
    }

    private static int scaleChannel(float channel, float peak) {
        return peak <= 0 ? 0 : Math.max(0, Math.min(255, Math.round(channel / peak * 255)));
    }
}
