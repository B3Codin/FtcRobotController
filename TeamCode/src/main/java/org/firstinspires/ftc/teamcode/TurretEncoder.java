package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/** Reads the shared encoder channel without accepting the SDK's placeholder zero. */
final class TurretEncoder {
    private TurretEncoder() { }

    /**
     * Unwinds to runOpMode's cleanup when STOP interrupts a read.
     * Catch only at the outer runOpMode boundary, immediately before its finally block.
     */
    static final class Stopped extends RuntimeException {
        private Stopped() {
            super("Turret encoder read cancelled by OpMode STOP");
        }
    }

    /** Null means pause only the turret and try again on the next control loop. */
    static Integer read(LinearOpMode opMode, LynxModule hub, int port) {
        return read(() -> {
            // getBulkData always sends a fresh request, regardless of the caching mode.
            LynxModule.BulkData data = hub.getBulkData();
            return data.isFake() ? null : data.getMotorCurrentPosition(port);
        }, opMode::isStopRequested);
    }

    // The source returns null for a failed bulk read; every integer, including zero, is valid.
    // Injectable I/O lets regression tests exercise STOP arriving inside a Hub request.
    static Integer read(Supplier<Integer> source, BooleanSupplier stopRequested) {
        checkStopped(stopRequested);
        Integer ticks = source.get();
        // STOP can arrive while getBulkData is waiting, even if the response looks valid.
        checkStopped(stopRequested);
        // Do not block the drivetrain with retry sleeps, or substitute a false zero.
        return ticks;
    }

    private static void checkStopped(BooleanSupplier stopRequested) {
        if (stopRequested.getAsBoolean() || Thread.currentThread().isInterrupted()) {
            throw new Stopped();
        }
    }
}
