package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

/** Both flywheels use 6000 RPM motors with 28 encoder ticks per motor revolution. */
final class FlywheelHardware {
    // Three motor turns drive two wheel turns. All RPM values below are at the wheel.
    private static final double MOTOR_REVS_PER_WHEEL_REV = 3.0 / 2.0;
    static final double MAX_RPM = 6000.0 / MOTOR_REVS_PER_WHEEL_REV;
    static final double TICKS_PER_REV = 28.0 * MOTOR_REVS_PER_WHEEL_REV;

    private FlywheelHardware() { }

    static double readRpm(DcMotorEx motor) {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    static void setRpm(DcMotorEx motor, double rpm) {
        motor.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    static void configureMotorType(DcMotorEx motor) {
        // SDK motor types can be shared with other devices.
        MotorConfigurationType type = motor.getMotorType().clone();
        type.setMaxRPM(MAX_RPM);
        type.setTicksPerRev(TICKS_PER_REV);
        type.setGearing(MOTOR_REVS_PER_WHEEL_REV);
        motor.setMotorType(type);
    }

    static void configureVelocity(DcMotorEx motor) {
        motor.setPower(0.0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        configureMotorType(motor);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    static void configureFrontVelocity(DcMotorEx motor) {
        configureVelocity(motor);
        motor.setVelocityPIDFCoefficients(60.0, 0.0, 0.0, 12.0);
    }

    static void configureBackVelocity(DcMotorEx motor) {
        configureVelocity(motor);
        motor.setVelocityPIDFCoefficients(20.0, 0.0, 0.0, 12.0);
    }
}
