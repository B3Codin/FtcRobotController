package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;

/** Capture one robot-relative bearing per shot using the V5 turret controller. */
final class AutoTurret {
    private final IntSupplier encoder;
    private final DoubleSupplier seconds;
    private final TurretAngle angle = new TurretAngle();
    private final TeleRedV5.SmoothTurretController controller = new TeleRedV5.SmoothTurretController();
    private double targetDegrees = Double.NaN;

    AutoTurret(IntSupplier encoder, DoubleSupplier seconds) {
        this.encoder = encoder;
        this.seconds = seconds;
    }

    void zero() {
        angle.reset(encoder.getAsInt(), 0);
    }

    double sampleForHandoff() {
        angle.sample(encoder.getAsInt());
        // V4 still needs accumulated travel. V5 wraps the saved angle at START.
        return angle.ticks() / TurretAngle.TICKS_PER_DEGREE;
    }

    double angleDegrees() { return angle.degrees(); }
    double targetDegrees() { return targetDegrees; }
    double errorDegrees() { return TurretAngle.error(targetDegrees, angle.degrees()); }

    /** A missing or invalid pose leaves this shot stopped until its existing deadline. */
    boolean beginAim(Pose poseMm) {
        targetDegrees = poseMm == null ? Double.NaN : new TeleRedV5.TurretTarget(
                poseMm.x(), poseMm.y(), poseMm.heading()).idealTheta;
        if (!Double.isFinite(targetDegrees)) return false;
        angle.sample(encoder.getAsInt());
        controller.rebase(angle.degrees(), angle.ticks(), seconds.getAsDouble());
        return true;
    }

    boolean aligned() {
        return Double.isFinite(targetDegrees) && "ALIGNED".equals(controller.phase);
    }

    double updateAim() {
        if (!Double.isFinite(targetDegrees) || "FAULT".equals(controller.phase)) return 0.0;
        angle.sample(encoder.getAsInt());
        // Retain the existing autonomous Panels gains and power limits.
        TurretAimController.Settings settings = TurretAimController.Settings.continuous(
                JackbotsTeleOpv3.TURRET_P, JackbotsTeleOpv3.TURRET_I,
                JackbotsTeleOpv3.TURRET_D, JackbotsTeleOpv3.TURRET_F,
                JackbotsTeleOpv3.TURRET_MIN_SPEED, JackbotsTeleOpv3.TURRET_MAX_SPEED,
                0.2, JackbotsTeleOpv3.TURRET_TOLERANCE_DEGREES);
        return controller.update(angle.degrees(), angle.ticks(), seconds.getAsDouble(),
                false, false, settings, true, TeleRedV5.OdometryHealth.READY, targetDegrees);
    }
}
