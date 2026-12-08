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
 * Front speed is fixed; back speed follows the distance to the selected field goal.
 * PIDF gains remain live in Panels under PIDTuning; RPM targets are automatic.
 * Initialize at AutoV1's starting position; odometry uses its millimeter field frame.
 */
@TeleOp(name = "rpmTest", group = "Tuning")
public class rpmTest extends LinearOpMode {
    // Negative RPM preserves the existing firing direction.
    private static final double FRONT_TARGET_RPM = -1150.0;
    private static final Pose FRONT_GOAL_MM = new Pose(1433.0, -1494.0, 0);
    private static final Pose BACK_GOAL_MM = new Pose(2241.0, -1500.0, 0);
    // Same goal-selection boundary as the alliance TeleOps; midfield uses front.
    private static final double GOAL_SWITCH_X_MM = 1829.0;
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
                Pose poseMm = AutoGeometry.robotPoseMm(odometry.pose());
                reportTelemetry(motors, ticksPerSecondPerRPM, targetRPM(poseMm), poseMm);
                sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                odometry.update();
                Pose poseMm = AutoGeometry.robotPoseMm(odometry.pose());

                boolean run = gamepad1.a && !gamepad1.b;
                // Only PIDF gains are shared with Panels; manual RPM edits have no effect.
                PIDFCoefficients[] gains = {PIDTuning.gains(0), PIDTuning.gains(1)};
                double[] targetRPM = targetRPM(poseMm);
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
                reportTelemetry(motors, ticksPerSecondPerRPM, targetRPM, poseMm);
                sleep(20);
            }
        } finally {
            for (DcMotorEx motor : motors) {
                if (motor != null) motor.setPower(0.0);
            }
        }
    }

    /** Targets use the robot's field X/Y in mm, independent of chassis heading. */
    static double[] targetRPM(Pose poseMm) {
        if (positionProblem(poseMm) != null) return new double[] {0.0, 0.0};
        Pose goal = selectedGoal(poseMm.x());
        double dx = poseMm.x() - goal.x();
        double dy = poseMm.y() - goal.y();
        // Five-point fit, calibrated at distances of approximately 844..2131 mm.
        // Reused for the back goal assuming the same height and shooting geometry.
        double backRPM = -(1561.55 + 0.000162638 * (dx * dx + dy * dy));
        return new double[] {FRONT_TARGET_RPM, backRPM};
    }

    static Pose selectedGoal(double robotXmm) {
        return robotXmm > GOAL_SWITCH_X_MM ? BACK_GOAL_MM : FRONT_GOAL_MM;
    }

    private static String positionProblem(Pose poseMm) {
        if (!Double.isFinite(poseMm.x()) || !Double.isFinite(poseMm.y())) {
            return "Invalid odometry position: flywheels disabled";
        }
        return null;
    }

    private void reportTelemetry(DcMotorEx[] motors, double[] ticksPerSecondPerRPM,
                                 double[] targetRPM, Pose pose) {
        telemetry.addLine("Hold gamepad1 A: run flywheels | B: stop override");
        telemetry.addLine("Initialize at AutoV1's starting position; RPM targets adjust automatically.");
        String problem = positionProblem(pose);
        telemetry.addData("RPM mode", problem == null ? "Automatic" : problem);
        Pose goal = selectedGoal(pose.x());
        telemetry.addData("Selected goal", goal == BACK_GOAL_MM ? "Back" : "Front");
        telemetry.addData("Goal X / Y (mm)", "%.1f / %.1f", goal.x(), goal.y());
        telemetry.addData("Goal distance (mm)", "%.1f",
                Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()));
        for (int index = 0; index < motors.length; index++) {
            telemetry.addData(MOTOR_NAMES[index] + " RPM target / actual", "%.0f / %.1f",
                    targetRPM[index], motors[index].getVelocity() / ticksPerSecondPerRPM[index]);
        }
        // Display the same converted pose used to compute the RPM targets.
        telemetry.addData("Xmm", "%.2f", pose.x());
        telemetry.addData("Ymm", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
