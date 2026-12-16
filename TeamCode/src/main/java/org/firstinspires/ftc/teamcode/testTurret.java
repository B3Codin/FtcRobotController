package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "testTurret", group = "Testing")
public class testTurret extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor turretLeft = hardwareMap.get(DcMotor.class, "turretLeft");
        DcMotor turretRight = hardwareMap.get(DcMotor.class, "turretRight");

        turretLeft.setPower(0.0);
        turretRight.setPower(0.0);
        turretLeft.setDirection(DcMotor.Direction.FORWARD);
        turretRight.setDirection(DcMotor.Direction.FORWARD);
        turretLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        int speedSteps = 5;
        boolean previousDpadUp = false;
        boolean previousDpadDown = false;

        telemetry.addLine("Hold gamepad1 LB: left negative, right positive");
        telemetry.addLine("Hold gamepad1 RB: left positive, right negative");
        telemetry.addLine("D-pad up/down: adjust speed by 0.1 (0.0 to 1.0)");
        telemetry.addLine("Release both or hold both to stop.");
        telemetry.addData("Speed", "%.1f", speedSteps / 10.0);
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

                turretLeft.setPower(leftPower);
                turretRight.setPower(-leftPower);

                telemetry.addData("Speed", "%.1f", speed);
                telemetry.addData("turretLeft power", leftPower);
                telemetry.addData("turretRight power", -leftPower);
                telemetry.update();
                idle();
            }
        } finally {
            turretLeft.setPower(0.0);
            turretRight.setPower(0.0);
        }
    }
}
