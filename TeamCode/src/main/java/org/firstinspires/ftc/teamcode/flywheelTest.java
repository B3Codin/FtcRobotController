package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Runs both encoder velocity loops while gamepad1 A is held (B overrides).
 * Edit RPM and PIDF live in Panels under PIDTuning, shared with the tuner.
 * D-pad up/down adjusts front speed; Y/X adjusts back speed, 100 RPM per press.
 * Initialize at AutoV1's starting position; odometry uses its millimeter field frame.
 */
@TeleOp(name = "flywheelTest", group = "Tuning")
public class flywheelTest extends LinearOpMode {
    private static final double RPM_STEP = 100.0;
    private static final String[] MOTOR_NAMES = {"flyFront", "flyBack"};

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx[] motors = {
                hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[0]),
                hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[1])
        };
        PIDFCoefficients[] appliedPIDF = new PIDFCoefficients[2];

        try {
            for (DcMotorEx motor : motors) {
                if (motor != null) motor.setPower(0.0);
            }
            if (motors[0] == null || motors[1] == null) {
                telemetry.addData("Error", "Missing flyFront or flyBack motor");
                telemetry.update();
                waitForStart();
                return;
            }
            PIDTuning.configureMotor(motors[0], 0);
            PIDTuning.configureMotor(motors[1], 1);
            double[] ticksPerSecondPerRPM = {
                    PIDTuning.ticksPerSecondPerRPM(0), PIDTuning.ticksPerSecondPerRPM(1)
            };
            PinpointLocalizer odometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            odometry.setPose(AutoV1.START_POSE);

            telemetry.setMsTransmissionInterval(100);
            while (opModeInInit()) {
                odometry.update();
                reportTelemetry(motors, ticksPerSecondPerRPM,
                        new double[] {PIDTuning.FRONT_TARGET_RPM, PIDTuning.BACK_TARGET_RPM}, odometry);
                sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;

            boolean previousUp = false, previousDown = false, previousY = false, previousX = false;
            while (opModeIsActive()) {
                odometry.update();
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                boolean y = gamepad1.y, x = gamepad1.x;
                double frontChange = 0.0, backChange = 0.0;
                if (up && !previousUp) frontChange += RPM_STEP;
                if (down && !previousDown) frontChange -= RPM_STEP;
                if (y && !previousY) backChange += RPM_STEP;
                if (x && !previousX) backChange -= RPM_STEP;
                PIDTuning.adjustTargetRPM(0, frontChange, false);
                PIDTuning.adjustTargetRPM(1, backChange, false);
                previousUp = up;
                previousDown = down;
                previousY = y;
                previousX = x;

                boolean run = gamepad1.a && !gamepad1.b;
                // Read the same Panels values as PIDTuning on every loop, not just INIT.
                PIDFCoefficients[] gains = {PIDTuning.gains(0), PIDTuning.gains(1)};
                double[] targetRPM = {PIDTuning.FRONT_TARGET_RPM, PIDTuning.BACK_TARGET_RPM};
                for (int index = 0; index < motors.length; index++) {
                    DcMotorEx motor = motors[index];
                    String problem = PIDTuning.settingsProblem(gains[index], targetRPM[index], index);
                    if (problem != null) {
                        motor.setPower(0.0);
                        telemetry.addData(MOTOR_NAMES[index] + " error", problem);
                    } else {
                        appliedPIDF[index] = PIDTuning.applyGains(motor, gains[index], appliedPIDF[index]);
                        if (run && targetRPM[index] != 0.0) {
                            motor.setVelocity(targetRPM[index] * ticksPerSecondPerRPM[index]);
                        } else {
                            motor.setPower(0.0);
                        }
                    }
                }
                reportTelemetry(motors, ticksPerSecondPerRPM, targetRPM, odometry);
                sleep(20);
            }
        } finally {
            for (DcMotorEx motor : motors) {
                if (motor != null) motor.setPower(0.0);
            }
        }
    }

    private void reportTelemetry(DcMotorEx[] motors, double[] ticksPerSecondPerRPM,
                                 double[] targetRPM, PinpointLocalizer odometry) {
        for (int index = 0; index < motors.length; index++) {
            telemetry.addData(MOTOR_NAMES[index] + " RPM target / actual", "%.0f / %.1f",
                    targetRPM[index], motors[index].getVelocity() / ticksPerSecondPerRPM[index]);
        }
        // Use AutoV1's axis rotation, inch-to-mm conversion, and heading offset.
        Pose pose = AutoGeometry.robotPoseMm(odometry.pose());
        telemetry.addData("Xmm", "%.2f", pose.x());
        telemetry.addData("Ymm", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
