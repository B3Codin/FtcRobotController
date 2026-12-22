package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import java.lang.reflect.Proxy;

/** Shared encoder conversion, live PIDF updates, and signed RPM limits for both op modes. */
public final class FlywheelVelocityTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-9, message + ": " + actual);
    }

    private static final class MotorSpy {
        MotorConfigurationType type = new MotorConfigurationType();
        DcMotor.RunMode mode;
        DcMotor.Direction direction;
        DcMotor.ZeroPowerBehavior zeroPowerBehavior;
        double power = 1;
        double ticksPerSecond;
        int gainWrites;
        PIDFCoefficients gains;
        final DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "getMotorType": return type;
                        case "setMotorType": type = (MotorConfigurationType) args[0]; break;
                        case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                        case "setDirection": direction = (DcMotor.Direction) args[0]; break;
                        case "setZeroPowerBehavior": zeroPowerBehavior = (DcMotor.ZeroPowerBehavior) args[0]; break;
                        case "setPower": power = (double) args[0]; break;
                        case "setVelocity": ticksPerSecond = (double) args[0]; break;
                        case "getVelocity": return ticksPerSecond;
                        case "setVelocityPIDFCoefficients":
                            gainWrites++;
                            gains = new PIDFCoefficients((double) args[0], (double) args[1],
                                    (double) args[2], (double) args[3]);
                            break;
                        default: throw new AssertionError("Unexpected motor call: " + method.getName());
                    }
                    return null;
                });
    }

    private static void gearedOutput() {
        MotorSpy spy = new MotorSpy();
        for (int sign : new int[] {-1, 1}) {
            FlywheelHardware.setRpm(spy.motor, sign * 4000);
            near(spy.ticksPerSecond, sign * 2800, "Full wheel speed uses the full motor encoder rate");
            near(FlywheelHardware.readRpm(spy.motor), sign * 4000, "Signed full-speed telemetry");
            FlywheelHardware.setRpm(spy.motor, sign * 1800);
            near(spy.ticksPerSecond, sign * 1260, "Fixed shot target accounts for gearing");
            spy.ticksPerSecond = sign * 42;
            near(FlywheelHardware.readRpm(spy.motor), sign * 60, "One wheel revolution per second");
            spy.ticksPerSecond = sign * 2870;
            near(FlywheelHardware.readRpm(spy.motor), sign * 4100, "Actual overspeed remains visible");
        }
    }

    private static void checkGearing(MotorSpy spy) {
        near(spy.type.getTicksPerRev(), 42, "28 motor encoder ticks scale to 42 per wheel revolution");
        near(spy.type.getMaxRPM(), 4000, "Geared wheel RPM rating");
        near(spy.type.getGearing(), 1.5, "Three motor turns drive two wheel turns");
    }

    private static void matchConfigurations() {
        MotorSpy front = new MotorSpy();
        MotorSpy back = new MotorSpy();
        FlywheelHardware.configureFrontVelocity(front.motor);
        FlywheelHardware.configureBackVelocity(back.motor);
        checkGearing(front);
        checkGearing(back);
        near(front.gains.p, 60, "Front velocity P is preserved");
        near(back.gains.p, 20, "Back velocity P is preserved");

        MotorSpy powerFront = new MotorSpy();
        AutoV1.FrontFlywheel.configure(powerFront.motor);
        checkGearing(powerFront);
        expect(powerFront.mode == DcMotor.RunMode.RUN_WITHOUT_ENCODER, "Power mode still uses open-loop control");
        expect(powerFront.direction == DcMotor.Direction.REVERSE, "Positive power keeps firing direction");
        near(powerFront.power, 0, "Power mode starts stopped");
        AutoV1.FrontFlywheel.setEnabled(powerFront.motor, true);
        near(powerFront.power, 1, "Front wheel still uses full power");
        AutoV1.FrontFlywheel.setEnabled(powerFront.motor, false);
        near(powerFront.power, 0, "Front wheel stops on disable");
    }

    private static void motorConfigurationAndLiveGains() {
        // Saved gains are intentionally tunable; they need not equal the initial F estimate.
        expect(PIDTuning.settingsProblem(PIDTuning.gains(0), PIDTuning.FRONT_TARGET_RPM) == null,
                "Saved front tuning values are valid");
        expect(PIDTuning.settingsProblem(PIDTuning.gains(1), PIDTuning.BACK_TARGET_RPM) == null,
                "Saved back tuning values are valid");

        PIDTuning.FRONT_P = 2; PIDTuning.FRONT_I = 3; PIDTuning.FRONT_D = 4; PIDTuning.FRONT_F = 5;
        PIDTuning.BACK_P = 6; PIDTuning.BACK_I = 7; PIDTuning.BACK_D = 8; PIDTuning.BACK_F = 9;
        for (int index = 0; index < 2; index++) {
            MotorSpy spy = new MotorSpy();
            MotorConfigurationType originalType = spy.type;
            originalType.setTicksPerRev(145.1);
            FlywheelHardware.configureVelocity(spy.motor);
            expect(spy.type != originalType, "Motor type is cloned, never changed for other motors");
            near(originalType.getTicksPerRev(), 145.1, "Shared SDK configuration stays intact");
            checkGearing(spy);
            near(spy.power, 0, "INIT leaves each motor off");
            expect(spy.mode == DcMotor.RunMode.RUN_USING_ENCODER, "Encoder feedback enabled");
            expect(spy.direction == DcMotor.Direction.FORWARD, "Signed targets determine direction");
            expect(spy.zeroPowerBehavior == DcMotor.ZeroPowerBehavior.FLOAT, "Stopped wheels coast");

            PIDFCoefficients applied = PIDTuning.applyGains(spy.motor, PIDTuning.gains(index), null);
            near(spy.gains.p, 2 + index * 4, "Separate live P reaches each motor");
            near(spy.gains.i, 3 + index * 4, "Separate live I reaches each motor");
            near(spy.gains.d, 4 + index * 4, "Separate live D reaches each motor");
            near(spy.gains.f, 5 + index * 4, "Separate live F reaches each motor");
            applied = PIDTuning.applyGains(spy.motor, PIDTuning.gains(index), applied);
            expect(spy.gainWrites == 1, "Unchanged gains do not repeatedly write to the Hub");
            if (index == 0) PIDTuning.FRONT_I = 10; else PIDTuning.BACK_I = 10;
            applied = PIDTuning.applyGains(spy.motor, PIDTuning.gains(index), applied);
            near(spy.gains.i, 10, "Live I edits apply after INIT");
            if (index == 0) PIDTuning.FRONT_D = 11; else PIDTuning.BACK_D = 11;
            PIDTuning.applyGains(spy.motor, PIDTuning.gains(index), applied);
            near(spy.gains.d, 11, "Live D edits apply after INIT");
            expect(spy.gainWrites == 3, "Each changed gain is sent to the Hub");
        }
    }

    private static double target(int index) {
        return index == 0 ? PIDTuning.FRONT_TARGET_RPM : PIDTuning.BACK_TARGET_RPM;
    }

    private static void rpmAdjustments() {
        for (int index = 0; index < 2; index++) {
            for (int sign : new int[] {-1, 1}) {
                if (index == 0) PIDTuning.FRONT_TARGET_RPM = sign * 100;
                else PIDTuning.BACK_TARGET_RPM = sign * 100;
                PIDTuning.adjustTargetRPM(index, -100, false);
                near(target(index), 0, "Can slow either motor to zero");
                PIDTuning.adjustTargetRPM(index, 100, false);
                near(target(index), sign * 100, "Restart from zero preserves direction");
                PIDTuning.adjustTargetRPM(index, 10000, false);
                near(target(index), sign * 4000, "Speed capped at the geared output rating");
                PIDTuning.adjustTargetRPM(index, 0, true);
                near(target(index), 0, "Reset zeros the RPM target");
                PIDTuning.adjustTargetRPM(index, 100, false);
                near(target(index), sign * 100, "Reset also preserves direction");
            }
        }
        PIDTuning.FRONT_TARGET_RPM = -1034;
        PIDTuning.BACK_TARGET_RPM = 2345;
        PIDTuning.adjustTargetRPM(0, 0, false);
        PIDTuning.adjustTargetRPM(1, 0, false);
        near(PIDTuning.FRONT_TARGET_RPM, -1034, "No gamepad input leaves front Panels edit intact");
        near(PIDTuning.BACK_TARGET_RPM, 2345, "No gamepad input leaves back Panels edit intact");
        PIDTuning.adjustTargetRPM(0, 100, false);
        near(PIDTuning.BACK_TARGET_RPM, 2345, "Front adjustment leaves back target alone");
    }

    private static void invalidSettings() {
        PIDFCoefficients valid = new PIDFCoefficients(1, 2, 3, 4);
        for (double rpm : new double[] {-4000, -2000, 0, 4000}) {
            expect(PIDTuning.settingsProblem(valid, rpm) == null, "Both wheels support the signed RPM range");
        }
        for (double rpm : new double[] {-4001, 4001, Double.NaN, Double.POSITIVE_INFINITY}) {
            expect(PIDTuning.settingsProblem(valid, rpm) != null, "Invalid Panels RPM cannot run");
        }
        for (double bad : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
            PIDFCoefficients[] invalid = {
                    new PIDFCoefficients(bad, 0, 0, 1), new PIDFCoefficients(0, bad, 0, 1),
                    new PIDFCoefficients(0, 0, bad, 1), new PIDFCoefficients(1, 0, 0, bad)
            };
            for (PIDFCoefficients gains : invalid) {
                expect(PIDTuning.settingsProblem(gains, -1000) != null,
                        "Invalid PIDF cannot reach the Hub");
            }
        }
        expect(PIDTuning.settingsProblem(new PIDFCoefficients(0, 0, 0, 0), -1000) != null,
                "All-zero gains cannot run the motor");
    }

    public static void main(String[] args) {
        gearedOutput();
        matchConfigurations();
        motorConfigurationAndLiveGains();
        rpmAdjustments();
        invalidSettings();
        System.out.println("Passed " + checks + " flywheel velocity checks.");
    }
}
