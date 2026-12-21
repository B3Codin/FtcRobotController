package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "testTurret", group = "Testing")
public class testTurret extends LinearOpMode {
    // 1:1 goBILDA 6000 RPM motors. Measure each motor shaft before the turret gearing.
    private static final double MOTOR_TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx turretLeft = hardwareMap.get(DcMotorEx.class, "turretLeft");
        DcMotorEx turretRight = hardwareMap.get(DcMotorEx.class, "turretRight");

        turretLeft.setPower(0.0);
        turretRight.setPower(0.0);
        turretLeft.setDirection(DcMotor.Direction.FORWARD);
        turretRight.setDirection(DcMotor.Direction.FORWARD);
        // Apply the selected power directly. Encoder velocity is still available for telemetry.
        turretLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        int speedSteps = 5;
        boolean previousDpadUp = false;
        boolean previousDpadDown = false;

        telemetry.setCaptionValueSeparator(": ");
        telemetry.addLine("Hold gamepad1 LB: left negative, right positive");
        telemetry.addLine("Hold gamepad1 RB: left positive, right negative");
        telemetry.addLine("D-pad up/down: adjust speed by 0.1 (0.0 to 1.0)");
        telemetry.addLine("Release both or hold both to stop.");
        telemetry.addData("Encoder ticks/rev", "Using %.0f | configured L %.1f, R %.1f",
                MOTOR_TICKS_PER_REV, turretLeft.getMotorType().getTicksPerRev(),
                turretRight.getMotorType().getTicksPerRev());
        telemetry.addData("Power setting", "%.1f", speedSteps / 10.0);
        telemetry.update();

        try {
            waitForStart();

            while (opModeIsActive()) {
                boolean dpadUp = gamepad1.dpad_up;
                boolean dpadDown = gamepad1.dpad_down;
                if (dpadUp && !previousDpadUp) {
                    speedSteps++;
                }
                if (dpadDown && !previousDpadDown) {
                    speedSteps--;
                }
                speedSteps = Math.max(0, Math.min(10, speedSteps));
                previousDpadUp = dpadUp;
                previousDpadDown = dpadDown;
                double speed = speedSteps / 10.0;

                boolean leftBumper = gamepad1.left_bumper;
                boolean rightBumper = gamepad1.right_bumper;
                double leftPower = 0.0;
                if (leftBumper && !rightBumper) {
                    leftPower = -speed;
                } else if (rightBumper && !leftBumper) {
                    leftPower = speed;
                }

                double rightPower = leftPower == 0.0 ? 0.0 : -leftPower;
                turretLeft.setPower(leftPower);
                turretRight.setPower(rightPower);

                telemetry.addData("turretLeftRPM", "%.1f", motorRpm(turretLeft));
                telemetry.addData("turretRightRPM", "%.1f", motorRpm(turretRight));
                telemetry.addData("Power setting", "%.1f", speed);
                telemetry.addData("turretLeft power", "%.1f", leftPower);
                telemetry.addData("turretRight power", "%.1f", rightPower);
                telemetry.update();
                idle();
            }
        } finally {
            turretLeft.setPower(0.0);
            turretRight.setPower(0.0);
        }
    }

    private static double motorRpm(DcMotorEx motor) {
        return motor.getVelocity() * 60.0 / MOTOR_TICKS_PER_REV;
    }
}
