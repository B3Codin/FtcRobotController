package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Stationary angle tuner using the V5 teleop's actual turret controller.
 * Gamepad 1 matches PIDTuning: A run/stop, B stop, left/right select,
 * up/down adjust, LB/RB smaller/larger gain step, X zero selected setting.
 * One turret uses both servos together, so Y captures straight-ahead zero.
 * Copy tuned gains to TeleRedV5/TeleBlueV5 defaults to keep them after restart.
 */
@Configurable
@TeleOp(name = "TurretPIDTuning", group = "Tuning")
public class TurretPIDTuning extends LinearOpMode {
    private static final int ENCODER_PORT = 0;
    static final double TICKS_PER_DEGREE = 8192.0 * (90.0 / 24.0) / 360.0;
    // Stay clear of the teleop controller's rear-travel pause at +/-175 degrees.
    static final double TARGET_LIMIT_DEGREES = 170.0;
    private static final double TARGET_STEP_DEGREES = 5.0;
    private static final String[] SETTINGS = {"P", "I", "D", "F", "Target angle"};
    private static final double[] GAIN_STEPS = {0.0001, 0.001, 0.01, 0.1, 1.0};

    // Live in Panels or with gamepad 1. F is friction feedforward, not velocity F.
    public static volatile double P = TeleRedV5.TURRET_P;
    public static volatile double I = TeleRedV5.TURRET_I;
    public static volatile double D = TeleRedV5.TURRET_D;
    public static volatile double F = TeleRedV5.TURRET_F;
    public static volatile double TARGET_DEGREES = 45.0;
    public static volatile double MIN_POWER = TeleRedV5.TURRET_MIN_SPEED;
    public static volatile double MAX_POWER = TeleRedV5.TURRET_MAX_SPEED;
    public static volatile double TOLERANCE_DEGREES = TeleRedV5.TURRET_TOLERANCE_DEGREES;

    private CRServo leftServo, rightServo;
    private LynxModule encoderHub;

    @Override
    public void runOpMode() throws InterruptedException {
        TuningControl tuning = new TuningControl();
        ElapsedTime clock = new ElapsedTime();
        try {
            leftServo = hardwareMap.get(CRServo.class, "leftTurretServo");
            rightServo = hardwareMap.get(CRServo.class, "rightTurretServo");
            setPower(0.0);
            // Same native encoder and servo directions as both V5 teleops.
            // Read the encoder directly; never reset the shared motor channel.
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                if (!hub.isParent()) {
                    if (encoderHub != null) {
                        throw new IllegalStateException("Multiple Expansion Hubs; select the turret encoder Hub explicitly.");
                    }
                    encoderHub = hub;
                }
            }
            if (encoderHub == null) {
                throw new IllegalStateException("Turret encoder needs the Expansion Hub on RS485.");
            }
            telemetry.setMsTransmissionInterval(100);
            // Seed edge detection so buttons held when INIT is pressed do not act.
            readControls(tuning, false);
            while (opModeInInit()) {
                readControls(tuning, false);
                tuning.update(readEncoder(), clock.seconds());
                showTelemetry(tuning, true);
                sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;
            // A held through START must be released and pressed again to run.
            readControls(tuning, false);
            tuning.update(readEncoder(), clock.seconds());
            while (opModeIsActive()) {
                readControls(tuning, true);
                double power = tuning.update(readEncoder(), clock.seconds());
                setPower(power);
                showTelemetry(tuning, false);
                sleep(20);
            }
        } catch (TurretEncoder.Stopped stopped) {
            // STOP during a Hub read is normal shutdown; always run the cleanup below.
        } finally {
            setPower(0.0);
        }
    }

    private Integer readEncoder() {
        return TurretEncoder.read(this, encoderHub, ENCODER_PORT);
    }

    private void readControls(TuningControl tuning, boolean active) {
        tuning.controls(gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y,
                gamepad1.dpad_left, gamepad1.dpad_right, gamepad1.dpad_up, gamepad1.dpad_down,
                gamepad1.left_bumper, gamepad1.right_bumper, active);
    }

    private void setPower(double power) {
        if (leftServo != null) leftServo.setPower(power);
        if (rightServo != null) rightServo.setPower(power);
    }

    private void showTelemetry(TuningControl tuning, boolean init) {
        telemetry.addData("Turret", init ? "INIT - " + tuning.status : tuning.status);
        telemetry.addData("Editing", "%s | step %.4f", SETTINGS[tuning.selectedSetting], tuning.step());
        telemetry.addData("Target (deg)", "%.1f", tuning.target);
        if (tuning.zeroEstablished) {
            telemetry.addData("Actual / error (deg)", "%.1f / %+.1f", tuning.angle, tuning.target - tuning.angle);
        } else {
            telemetry.addData("Actual / error (deg)", "Set straight-ahead zero with Y");
        }
        telemetry.addData("Power / speed (deg/s)", "%+.3f / %+.1f", tuning.power, tuning.controller.getVelocity());
        telemetry.addData("P / I / D / F", "%.4f / %.4f / %.4f / %.4f",
                tuning.settings.p, tuning.settings.i, tuning.settings.d, tuning.settings.f);
        telemetry.addData("Min / max power | tolerance", "%.2f / %.2f | +/-%.1f deg",
                tuning.settings.minPower, tuning.settings.maxPower, tuning.settings.angleToleranceDegrees);
        telemetry.addLine("Gamepad 1: A run/stop | B stop | Y set straight-ahead zero + stop");
        telemetry.addLine("D-pad L/R select | Up/Down adjust | X zero selected setting");
        telemetry.addLine("LB/RB smaller/larger gain step | Target step 5 deg (+/-170)");
        if (init) telemetry.addLine("Align turret straight ahead, press Y, then START. A begins aiming.");
        telemetry.update();
    }

    static TurretAimController.Settings settings() {
        double max = MAX_POWER;
        return new TurretAimController.Settings(P, I, D, F, MIN_POWER, max,
                0.2, max, 2 * TeleRedV5.TURRET_LIMIT_DEGREES, TOLERANCE_DEGREES);
    }

    static String settingsProblem(TurretAimController.Settings settings, double target) {
        if (!settings.valid()) return "Check PIDF, power limits and tolerance in Panels";
        if (settings.p == 0 && settings.i == 0 && settings.d == 0 && settings.f == 0) {
            return "PIDF are all zero";
        }
        if (!Double.isFinite(target) || Math.abs(target) > TARGET_LIMIT_DEGREES) {
            return "Target must be within +/-170 degrees";
        }
        return null;
    }

    /** Testable operator controls and zero reference; no hardware required. */
    static final class TuningControl {
        final TeleRedV5.SmoothTurretController controller = new TeleRedV5.SmoothTurretController();
        TurretAimController.Settings settings = settings();
        int selectedSetting, stepIndex = 1;
        boolean running, zeroRequested, zeroEstablished;
        private boolean encoderPaused;
        double target, angle, power;
        String status = "Align straight ahead, then press Y";
        private int zeroTicks;
        private boolean wasRunning, inputsSeeded;
        private boolean previousA, previousX, previousY, previousLeft, previousRight;
        private boolean previousUp, previousDown, previousLb, previousRb;

        void controls(boolean a, boolean b, boolean x, boolean y, boolean left, boolean right,
                      boolean up, boolean down, boolean lb, boolean rb, boolean active) {
            if (!inputsSeeded) {
                previousA = a;
                previousX = x;
                previousY = y;
                previousLeft = left;
                previousRight = right;
                previousUp = up;
                previousDown = down;
                previousLb = lb;
                previousRb = rb;
                inputsSeeded = true;
            }
            if (left && !previousLeft) selectedSetting = (selectedSetting + SETTINGS.length - 1) % SETTINGS.length;
            if (right && !previousRight) selectedSetting = (selectedSetting + 1) % SETTINGS.length;
            if (lb && !previousLb) stepIndex = Math.max(0, stepIndex - 1);
            if (rb && !previousRb) stepIndex = Math.min(GAIN_STEPS.length - 1, stepIndex + 1);
            double change = (up && !previousUp ? step() : 0) - (down && !previousDown ? step() : 0);
            boolean reset = x && !previousX;
            if (change != 0 || reset) adjust(change, reset);
            if (active && a && !previousA) running = !running;
            zeroRequested = y && !previousY;
            if (!active || b || zeroRequested) running = false;
            previousA = a;
            previousX = x;
            previousY = y;
            previousLeft = left;
            previousRight = right;
            previousUp = up;
            previousDown = down;
            previousLb = lb;
            previousRb = rb;
        }

        double step() { return selectedSetting == 4 ? TARGET_STEP_DEGREES : GAIN_STEPS[stepIndex]; }

        private void adjust(double change, boolean reset) {
            switch (selectedSetting) {
                case 0: P = reset ? 0 : Math.max(0, P + change); break;
                case 1: I = reset ? 0 : Math.max(0, I + change); break;
                case 2: D = reset ? 0 : Math.max(0, D + change); break;
                case 3: F = reset ? 0 : Math.max(0, F + change); break;
                case 4:
                    TARGET_DEGREES = reset ? 0 : Math.max(-TARGET_LIMIT_DEGREES,
                            Math.min(TARGET_LIMIT_DEGREES, TARGET_DEGREES + change));
                    break;
                default: break;
            }
        }

        double update(Integer rawTicks, double now) {
            settings = settings();
            target = TARGET_DEGREES;
            if (rawTicks == null) {
                encoderPaused = true;
                zeroRequested = false;
                power = 0;
                status = "Waiting for turret encoder; automatic retry";
                return power;
            }
            if (zeroRequested) {
                zeroTicks = rawTicks;
                zeroEstablished = true;
                controller.rebase(0, 0, now);
                zeroRequested = false;
            }
            long ticks = (long) rawTicks - zeroTicks;
            angle = ticks / TICKS_PER_DEGREE;
            if (encoderPaused) {
                controller.resumeEncoder(angle, ticks, now);
                encoderPaused = false;
            }
            String problem = settingsProblem(settings, target);
            if (!zeroEstablished || problem != null) {
                running = wasRunning = false;
                power = 0;
                controller.rebase(angle, ticks, now);
                status = problem != null ? "STOPPED: " + problem : "Align straight ahead, then press Y";
                return power;
            }
            if (running && !wasRunning) controller.rebase(angle, ticks, now);
            // Fixed robot-relative targets need no Pinpoint pose. Use the same
            // V5 pulse/PIDF/coast logic, limits, stall and direction protection.
            power = controller.update(angle, ticks, now, false, false, settings, running,
                    TeleRedV5.OdometryHealth.READY, target);
            if ("FAULT".equals(controller.phase) || "TRAVEL_LIMIT".equals(controller.phase)) {
                running = false;
                status = controller.getState();
            } else if (running) {
                status = "ALIGNED".equals(controller.phase) ? "ON TARGET" : "RUNNING - " + controller.phase;
            } else {
                status = "STOPPED - A to run";
            }
            wasRunning = running;
            return power;
        }
    }
}
