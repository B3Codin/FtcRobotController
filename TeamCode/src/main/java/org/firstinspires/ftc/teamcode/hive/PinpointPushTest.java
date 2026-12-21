package org.firstinspires.ftc.teamcode.hive;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/** Isolate pod counts from Pinpoint's position calculation. No drive or vision hardware. */
@TeleOp(name = "Pinpoint - Push Test", group = "Sensor")
public final class PinpointPushTest extends LinearOpMode {
    private static final class Reading {
        final int ticksX, ticksY;
        final double x, y, heading;

        Reading(GoBildaPinpointDriver odo) {
            ticksX = odo.getEncoderX();
            ticksY = odo.getEncoderY();
            x = odo.getPosX(DistanceUnit.INCH);
            y = odo.getPosY(DistanceUnit.INCH);
            heading = odo.getHeading(AngleUnit.RADIANS);
        }

        boolean finite() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
        }

        String since(Reading start) {
            // Project field displacement onto the robot's axes at the mark, even if
            // Pinpoint already had a nonzero position and heading when we started.
            double dx = x - start.x, dy = y - start.y;
            double c = Math.cos(start.heading), s = Math.sin(start.heading);
            return String.format(Locale.US,
                    "ticks X %+d Y %+d | F %+.2f L %+.2f in | turn %+.1f deg",
                    ticksX - start.ticksX, ticksY - start.ticksY,
                    c*dx + s*dy, -s*dx + c*dy,
                    AngleUnit.normalizeDegrees(Math.toDegrees(heading - start.heading)));
        }
    }

    @Override public void runOpMode() throws InterruptedException {
        PinpointConfig config = Constants.localizerConfig;
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        telemetry.setMsTransmissionInterval(100);
        Reading mark = null;
        String previous = "No completed push";
        boolean wasA = false, wasX = false, applied = false;
        int interruptions = 0;
        while (!isStopRequested()) {
            boolean a = gamepad1.a, x = gamepad1.x;
            boolean markPressed = isStarted() && a && !wasA;
            boolean applyPressed = isStarted() && x && !wasX;
            wasA = a;
            wasX = x;
            if (applyPressed && !applied) {
                // Opt-in comparison with the normal TeleOp settings. Never zero the device.
                odo.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), config.offsetUnits.get());
                if (config.ticksPerUnit.get().isPresent()) {
                    odo.setEncoderResolution(config.ticksPerUnit.get().getAsDouble(),
                            config.encoderResolutionUnit.get());
                } else {
                    odo.setEncoderResolution(config.podType.get());
                }
                odo.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
                applied = true;
                mark = null;
                previous = "Settings sent. Mark again.";
                markPressed = false;
            }

            odo.update();
            GoBildaPinpointDriver.DeviceStatus status = odo.getDeviceStatus();
            telemetry.clear();
            telemetry.addData("Pinpoint", "%s | device %.0f Hz", status, odo.getFrequency());
            telemetry.addLine(applied ? "Team pod settings sent"
                    : "As found. Optional X after START writes team pod settings.");
            Reading now = status == GoBildaPinpointDriver.DeviceStatus.READY ? new Reading(odo) : null;
            if (now == null || !now.finite()) {
                if (mark != null) {
                    interruptions++;
                    mark = null;
                    previous = "Push interrupted. Mark again when READY.";
                }
                telemetry.addLine("Waiting for valid Pinpoint data.");
            } else {
                if (markPressed) {
                    if (mark != null) previous = now.since(mark);
                    mark = now;
                }
                telemetry.addData("Encoder ticks", "X %d Y %d", now.ticksX, now.ticksY);
                telemetry.addData("Native pose", "%.2f, %.2f in, %.1f deg",
                        now.x, now.y, Math.toDegrees(now.heading));
                telemetry.addLine("START then A marks each stop. F = forward, L = left.");
                if (mark != null) telemetry.addData("Live", now.since(mark));
            }
            telemetry.addData("Previous", previous);
            telemetry.addData("Interrupted pushes", interruptions);
            telemetry.update();
            sleep(10);
        }
    }
}
