package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

/**
 * Tunes each flywheel's REV Hub encoder velocity PIDF loop.
 * Panels values are shared live with flywheelTest. Copy tuned values into these
 * defaults to preserve them after a Robot Controller restart.
 * Gamepad1: Y selects motor, A toggles selected motor, B stops both.
 * D-pad left/right selects P/I/D/F/RPM; up/down adjusts the selected setting.
 * Bumpers decrease/increase the gain step; X zeros the selected setting.
 */
@Configurable
@TeleOp(name = "PIDTuning", group = "Tuning")
public class PIDTuning extends LinearOpMode {
    // Shared specifications for both tuning op modes; index 0 = front, 1 = back.
    // Front: geared 1150 RPM (nominal 5.2:1). Back: direct-drive 6000 RPM.
    private static final double[] MOTOR_MAX_RPM = {1150.0, 6000.0};
    private static final double[] MOTOR_GEARING = {1.0 + 46.0 / 11.0, 1.0};
    // Encoder counts per motor-shaft revolution, before the gearbox.
    private static final double MOTOR_TICKS_PER_REV = 28.0;
    // Flywheel revolutions per gearbox output revolution.
    private static final double FLYWHEEL_RATIO = 1.0;

    private static final double RPM_STEP = 100.0;
    private static final String[] MOTOR_NAMES = {"flyFront", "flyBack"};
    private static final String[] SETTINGS = {"P", "I", "D", "F", "Target RPM"};
    private static final int RPM_SETTING = 4;
    private static final double[] COEFFICIENT_STEPS = {0.001, 0.01, 0.1, 1.0, 10.0};

    // Edit live in Panels or with gamepad 1. These are REV velocity-loop gains.
    public static volatile double FRONT_P = 0.0;
    public static volatile double FRONT_I = 0.0;
    public static volatile double FRONT_D = 0.0;
    public static volatile double FRONT_F = startingF(MOTOR_MAX_RPM[0], MOTOR_TICKS_PER_REV * MOTOR_GEARING[0]);
    public static volatile double FRONT_TARGET_RPM = -1000.0;
    public static volatile double BACK_P = 0.0;
    public static volatile double BACK_I = 0.0;
    public static volatile double BACK_D = 0.0;
    public static volatile double BACK_F = startingF(MOTOR_MAX_RPM[1], MOTOR_TICKS_PER_REV * MOTOR_GEARING[1]);
    public static volatile double BACK_TARGET_RPM = -1000.0;

    private final boolean[] running = new boolean[2];
    private final PIDFCoefficients[] appliedPIDF = new PIDFCoefficients[2];
    private int selectedMotor;
    private int selectedSetting;
    private int stepIndex = 2;
    private boolean previousA, previousX, previousY;
    private boolean previousLeft, previousRight, previousUp, previousDown;
    private boolean previousLeftBumper, previousRightBumper;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx[] motors = {
                hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[0]),
                hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[1])
        };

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

            configureMotor(motors[0], 0);
            configureMotor(motors[1], 1);
            double[] ticksPerSecondPerRPM = {ticksPerSecondPerRPM(0), ticksPerSecondPerRPM(1)};

            telemetry.setMsTransmissionInterval(100);
            telemetry.addData("Flywheels", "STOPPED");
            telemetry.addData("Front / back target RPM", "%.0f / %.0f", FRONT_TARGET_RPM, BACK_TARGET_RPM);
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                updateControls();
                // Snapshot each live value once per loop; Panels can edit them concurrently.
                PIDFCoefficients[] gains = {gains(0), gains(1)};
                double[] targetRPM = {FRONT_TARGET_RPM, BACK_TARGET_RPM};

                telemetry.addData("Editing", "%s %s | step %s", MOTOR_NAMES[selectedMotor],
                        SETTINGS[selectedSetting], selectedSetting == RPM_SETTING
                                ? RPM_STEP : COEFFICIENT_STEPS[stepIndex]);

                for (int index = 0; index < motors.length; index++) {
                    DcMotorEx motor = motors[index];
                    String problem = settingsProblem(gains[index], targetRPM[index], index);
                    String status;
                    if (problem != null) {
                        running[index] = false;
                        motor.setPower(0.0);
                        status = "STOPPED: " + problem;
                    } else {
                        appliedPIDF[index] = applyGains(motor, gains[index], appliedPIDF[index]);
                        if (running[index] && targetRPM[index] != 0.0) {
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
            // B/STOP removes power from both flywheels and lets them coast.
            for (DcMotorEx motor : motors) {
                if (motor != null) motor.setPower(0.0);
            }
        }
    }

    private void updateControls() {
        boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean leftBumper = gamepad1.left_bumper, rightBumper = gamepad1.right_bumper;

        if (y && !previousY) selectedMotor = 1 - selectedMotor;
        if (left && !previousLeft) selectedSetting = (selectedSetting + SETTINGS.length - 1) % SETTINGS.length;
        if (right && !previousRight) selectedSetting = (selectedSetting + 1) % SETTINGS.length;
        if (leftBumper && !previousLeftBumper) stepIndex = Math.max(0, stepIndex - 1);
        if (rightBumper && !previousRightBumper) stepIndex = Math.min(COEFFICIENT_STEPS.length - 1, stepIndex + 1);

        double change = 0.0;
        double step = selectedSetting == RPM_SETTING ? RPM_STEP : COEFFICIENT_STEPS[stepIndex];
        if (up && !previousUp) change += step;
        if (down && !previousDown) change -= step;
        boolean reset = x && !previousX;
        if (change != 0.0 || reset) {
            if (selectedMotor == 0) {
                switch (selectedSetting) {
                    case 0: FRONT_P = adjustedCoefficient(FRONT_P, change, reset); break;
                    case 1: FRONT_I = adjustedCoefficient(FRONT_I, change, reset); break;
                    case 2: FRONT_D = adjustedCoefficient(FRONT_D, change, reset); break;
                    case 3: FRONT_F = adjustedCoefficient(FRONT_F, change, reset); break;
                    case RPM_SETTING: adjustTargetRPM(0, change, reset); break;
                    default: break;
                }
            } else {
                switch (selectedSetting) {
                    case 0: BACK_P = adjustedCoefficient(BACK_P, change, reset); break;
                    case 1: BACK_I = adjustedCoefficient(BACK_I, change, reset); break;
                    case 2: BACK_D = adjustedCoefficient(BACK_D, change, reset); break;
                    case 3: BACK_F = adjustedCoefficient(BACK_F, change, reset); break;
                    case RPM_SETTING: adjustTargetRPM(1, change, reset); break;
                    default: break;
                }
            }
        }
        if (a && !previousA) running[selectedMotor] = !running[selectedMotor];
        if (gamepad1.b) {
            running[0] = false;
            running[1] = false;
        }
        previousA = a;
        previousX = x;
        previousY = y;
        previousLeft = left;
        previousRight = right;
        previousUp = up;
        previousDown = down;
        previousLeftBumper = leftBumper;
        previousRightBumper = rightBumper;
    }

    private static double adjustedCoefficient(double value, double change, boolean reset) {
        if (reset) return 0.0;
        return change == 0.0 ? value : Math.max(0.0, value + change);
    }

    static void adjustTargetRPM(int index, double change, boolean reset) {
        // Do not overwrite a live Panels edit when no gamepad adjustment was requested.
        if (change == 0.0 && !reset) return;
        if (index == 0) {
            FRONT_TARGET_RPM = adjustedRPM(FRONT_TARGET_RPM, change, reset, maxFlywheelRPM(0));
        } else {
            BACK_TARGET_RPM = adjustedRPM(BACK_TARGET_RPM, change, reset, maxFlywheelRPM(1));
        }
    }

    private static double adjustedRPM(double value, double change, boolean reset, double maxRPM) {
        // Up/down adjusts speed magnitude, keeping the motor's commanded direction.
        // Signed zero preserves direction after slowing to zero or resetting the target.
        double direction = value;
        if (reset) return Math.copySign(0.0, direction);
        double speed = Math.max(0.0, Math.min(maxRPM, Math.abs(value) + change));
        return Math.copySign(speed, direction);
    }

    static String settingsProblem(PIDFCoefficients gains, double targetRPM, int index) {
        if (!validCoefficient(gains.p) || !validCoefficient(gains.i)
                || !validCoefficient(gains.d) || !validCoefficient(gains.f)) {
            return "PIDF must be finite and nonnegative";
        }
        double maxRPM = maxFlywheelRPM(index);
        if (!Double.isFinite(targetRPM) || Math.abs(targetRPM) > maxRPM) {
            return "target outside +/- " + maxRPM + " RPM";
        }
        if (gains.p == 0.0 && gains.i == 0.0 && gains.d == 0.0 && gains.f == 0.0) {
            return "PIDF are all zero";
        }
        return null;
    }

    private static boolean validCoefficient(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }

    static PIDFCoefficients gains(int index) {
        return index == 0
                ? new PIDFCoefficients(FRONT_P, FRONT_I, FRONT_D, FRONT_F)
                : new PIDFCoefficients(BACK_P, BACK_I, BACK_D, BACK_F);
    }

    static PIDFCoefficients applyGains(DcMotorEx motor, PIDFCoefficients gains,
                                      PIDFCoefficients applied) {
        if (applied == null || gains.p != applied.p || gains.i != applied.i
                || gains.d != applied.d || gains.f != applied.f) {
            motor.setVelocityPIDFCoefficients(gains.p, gains.i, gains.d, gains.f);
            return gains;
        }
        return applied;
    }

    private static double maxFlywheelRPM(int index) {
        return MOTOR_MAX_RPM[index] * FLYWHEEL_RATIO;
    }

    static double ticksPerSecondPerRPM(int index) {
        return MOTOR_TICKS_PER_REV * MOTOR_GEARING[index] / (60.0 * FLYWHEEL_RATIO);
    }

    private static double startingF(double maxRPM, double ticksPerRev) {
        // REV velocity feedforward uses ticks/second and a full-output scale of 32767.
        return 32767.0 / (maxRPM * ticksPerRev / 60.0);
    }

    static void configureMotor(DcMotorEx motor, int index) {
        motor.setPower(0.0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Clone first: SDK motor-type objects can be shared by other motors.
        MotorConfigurationType type = motor.getMotorType().clone();
        type.setMaxRPM(MOTOR_MAX_RPM[index]);
        type.setTicksPerRev(MOTOR_TICKS_PER_REV * MOTOR_GEARING[index]);
        type.setGearing(MOTOR_GEARING[index]);
        motor.setMotorType(type);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
