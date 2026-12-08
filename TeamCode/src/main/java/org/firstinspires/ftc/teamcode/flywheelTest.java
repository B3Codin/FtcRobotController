package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Runs both encoder velocity loops while gamepad1 A is held (B overrides).
 * Edit RPM and PIDF live in Panels under PIDTuning, shared with the tuner.
 * D-pad up/down adjusts front speed; Y/X adjusts back speed, 100 RPM per press.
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

            telemetry.setMsTransmissionInterval(100);
            telemetry.addData("Flywheels", "STOPPED");
            telemetry.addData("Front / back target RPM", "%.0f / %.0f",
                    PIDTuning.FRONT_TARGET_RPM, PIDTuning.BACK_TARGET_RPM);
            telemetry.update();
            waitForStart();

            boolean previousUp = false, previousDown = false, previousY = false, previousX = false;
            while (opModeIsActive()) {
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
                    String status;
                    if (problem != null) {
                        motor.setPower(0.0);
                        status = "STOPPED: " + problem;
                    } else {
                        appliedPIDF[index] = PIDTuning.applyGains(motor, gains[index], appliedPIDF[index]);
                        if (run && targetRPM[index] != 0.0) {
                            motor.setVelocity(targetRPM[index] * ticksPerSecondPerRPM[index]);
                            status = "RUNNING";
                        } else {
                            motor.setPower(0.0);
                            status = "STOPPED";
                        }
                    }

                    double measuredRPM = motor.getVelocity() / ticksPerSecondPerRPM[index];
                    String name = MOTOR_NAMES[index];
                    telemetry.addData(name + " status", status);
                    telemetry.addData(name + " RPM target / actual / error", "%.0f / %.1f / %.1f",
                            targetRPM[index], measuredRPM, targetRPM[index] - measuredRPM);
                    telemetry.addData(name + " P / I / D / F", "%.4f / %.4f / %.4f / %.4f",
                            gains[index].p, gains[index].i, gains[index].d, gains[index].f);
                }
                telemetry.update();
                sleep(20);
            }
        } finally {
            for (DcMotorEx motor : motors) {
                if (motor != null) motor.setPower(0.0);
            }
        }
    }
}
