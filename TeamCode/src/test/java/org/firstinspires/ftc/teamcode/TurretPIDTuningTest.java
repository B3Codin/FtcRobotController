package org.firstinspires.ftc.teamcode;

/** Operator sequences for the stationary turret tuner, without robot hardware. */
public final class TurretPIDTuningTest {
    private static final int A = 1, B = 2, X = 4, Y = 8, LEFT = 16, RIGHT = 32;
    private static final int UP = 64, DOWN = 128, LB = 256, RB = 512;
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static void near(double actual, double expected, String message) {
        expect(Math.abs(actual - expected) < 1e-9, message + ": expected " + expected + ", got " + actual);
    }

    private static void defaults() {
        TurretPIDTuning.P = 0.0075;
        TurretPIDTuning.I = 0;
        TurretPIDTuning.D = 0.0015;
        TurretPIDTuning.F = 0.08;
        TurretPIDTuning.TARGET_DEGREES = 45;
        TurretPIDTuning.MIN_POWER = 0;
        TurretPIDTuning.MAX_POWER = 0.35;
        TurretPIDTuning.TOLERANCE_DEGREES = 2;
    }

    private static final class Rig {
        final TurretPIDTuning.TuningControl tuning = new TurretPIDTuning.TuningControl();
        int rawTicks = 12000;
        double now;
        boolean active = true;

        double step(int buttons) {
            now += 0.02;
            tuning.controls((buttons & A) != 0, (buttons & B) != 0, (buttons & X) != 0,
                    (buttons & Y) != 0, (buttons & LEFT) != 0, (buttons & RIGHT) != 0,
                    (buttons & UP) != 0, (buttons & DOWN) != 0, (buttons & LB) != 0,
                    (buttons & RB) != 0, active);
            return tuning.update(rawTicks, now);
        }

        double press(int buttons) {
            step(0);
            return step(buttons);
        }
    }

    private static void buttonsAndZero() {
        defaults();
        Rig rig = new Rig();
        near(rig.step(A | Y | UP), 0, "Buttons held at INIT cannot start or zero the turret");
        expect(!rig.tuning.zeroEstablished, "Held Y requires a fresh press");
        near(TurretPIDTuning.P, 0.0075, "Held Up at INIT cannot edit a gain");
        near(rig.press(A), 0, "A cannot start before straight-ahead zero");
        expect(!rig.tuning.running, "Blocked start is not queued");
        rig.active = false;
        near(rig.press(Y), 0, "Zero is available during INIT without movement");
        expect(rig.tuning.zeroEstablished, "Y establishes the reference");
        near(rig.tuning.angle, 0, "Y uses the current raw count as zero");
        near(rig.press(A), 0, "A cannot run during INIT");
        rig.active = true;
        near(rig.step(A), 0, "A held through START cannot begin motion");
        expect(rig.press(A) > 0, "Fresh A starts aiming");
        expect(rig.step(A) > 0 && rig.tuning.running, "Held A does not toggle repeatedly");
        near(rig.press(B | A), 0, "B wins over a simultaneous A press");
        expect(!rig.tuning.running, "B leaves the turret stopped");
        expect(rig.press(A) > 0, "A restarts after B");
        near(rig.press(A), 0, "A toggles an active move off");
        rig.rawTicks += 800;
        near(rig.press(Y | A), 0, "Re-zero stops even with A pressed");
        near(rig.tuning.angle, 0, "Re-zero updates the software reference");
        rig.rawTicks += 128;
        near(rig.step(Y | A), 0, "Holding zero leaves motion off");
        near(rig.tuning.angle, 1.5, "Held Y cannot repeatedly erase encoder movement");
    }

    private static void settingControls() {
        defaults();
        Rig rig = new Rig();
        rig.step(0);
        rig.press(UP);
        near(TurretPIDTuning.P, 0.0085, "Up increments P by the displayed gain step");
        rig.step(UP);
        near(TurretPIDTuning.P, 0.0085, "Held Up changes a setting once");
        rig.press(LB);
        near(rig.tuning.step(), 0.0001, "LB selects a smaller gain step");
        rig.press(DOWN);
        near(TurretPIDTuning.P, 0.0084, "Down decrements the selected gain");
        rig.press(RB);
        near(rig.tuning.step(), 0.001, "RB selects a larger gain step");
        rig.press(X);
        rig.press(DOWN);
        near(TurretPIDTuning.P, 0, "X zeros the setting and gains cannot go negative");
        rig.press(RIGHT);
        rig.press(UP);
        near(TurretPIDTuning.I, 0.001, "Right selects I");
        rig.press(RIGHT);
        rig.press(UP);
        near(TurretPIDTuning.D, 0.0025, "Right selects D");
        rig.press(RIGHT);
        rig.press(UP);
        near(TurretPIDTuning.F, 0.081, "Right selects F");
        rig.press(RIGHT);
        near(rig.tuning.step(), 5, "Target angle has its own five-degree step");
        rig.press(UP);
        near(TurretPIDTuning.TARGET_DEGREES, 50, "Up increases target angle");
        rig.press(X);
        rig.press(DOWN);
        near(TurretPIDTuning.TARGET_DEGREES, 355, "Down wraps from zero to 355");
        rig.press(UP);
        near(TurretPIDTuning.TARGET_DEGREES, 0, "Up wraps from 355 to zero");
        TurretPIDTuning.TARGET_DEGREES = 180;
        rig.press(UP);
        near(TurretPIDTuning.TARGET_DEGREES, 185, "Step through the rear bearing");
        rig.press(DOWN);
        near(TurretPIDTuning.TARGET_DEGREES, 180, "Step back to the rear bearing");
        rig.press(RIGHT);
        expect(rig.tuning.selectedSetting == 0, "Right wraps from target to P");
        rig.press(LEFT);
        expect(rig.tuning.selectedSetting == 4, "Left wraps from P to target");
        TurretPIDTuning.P = 0.0123;
        rig.step(0);
        near(rig.tuning.settings.p, 0.0123, "An idle gamepad preserves live Panels edits");
    }

    private static void motionAndFaults() {
        defaults();
        Rig rig = new Rig();
        rig.press(Y);
        TeleRedV5.SmoothTurretController red = new TeleRedV5.SmoothTurretController();
        TeleBlueV5.SmoothTurretController blue = new TeleBlueV5.SmoothTurretController();
        red.rebase(0, 0, rig.now + 0.02);
        blue.rebase(0, 0, rig.now + 0.02);
        for (int delta : new int[] {0, 100, 300, 700, 1500, 3000, 3840}) {
            rig.rawTicks = 12000 + delta;
            double power = rig.step(A);
            near(power, red.update(rig.tuning.angle, delta, rig.now, false, false,
                    rig.tuning.settings, true, TeleRedV5.OdometryHealth.READY, 45),
                    "Tuner matches red V5 motion");
            near(power, blue.update(rig.tuning.angle, delta, rig.now, false, false,
                    rig.tuning.settings, true, TeleBlueV5.OdometryHealth.READY, 45),
                    "Tuner matches blue V5 motion");
            expect(Math.abs(power) <= 0.35, "Both servos stay within the power cap");
        }
        near(rig.tuning.power, 0, "Reaching the target stops both servos");
        expect(rig.tuning.status.equals("ON TARGET"), "Telemetry names successful alignment");

        rig = new Rig();
        rig.press(Y);
        rig.press(A);
        rig.now += 1.1;
        near(rig.step(A), 0, "A stalled turret stops");
        expect(!rig.tuning.running && rig.tuning.status.contains("No turret movement"), "Stall is visible and disarms run");
        near(rig.step(A), 0, "Held A cannot retry a fault");
        expect(rig.press(A) > 0, "A fresh press retries after a fault");
        TurretPIDTuning.P = Double.NaN;
        near(rig.step(0), 0, "Invalid live gains immediately stop motion");
        expect(!rig.tuning.running, "Fixing invalid gains requires a new run command");
        defaults();
        near(rig.step(0), 0, "Valid gains cannot restart by themselves");
        TurretPIDTuning.TARGET_DEGREES = 180;
        expect(rig.press(A) > 0, "A half turn from zero uses the clockwise tie break");
        TurretPIDTuning.TARGET_DEGREES = Double.POSITIVE_INFINITY;
        near(rig.step(0), 0, "Nonfinite target stops motion");
        expect(!rig.tuning.running, "Bad target disarms the tuner");
        defaults();
        TurretPIDTuning.P = TurretPIDTuning.I = TurretPIDTuning.D = TurretPIDTuning.F = 0;
        near(rig.press(A), 0, "All-zero gains cannot produce breakaway pulses");
        expect(rig.tuning.status.contains("all zero"), "Explain all-zero gains");
    }

    private static void wrappedMotion() {
        defaults();
        for (int direction : new int[] {-1, 1}) {
            Rig rig = new Rig();
            rig.press(Y);
            // Start 6 degrees from zero after two complete turns.
            rig.rawTicks -= direction * (2 * 30720 + 512);
            TurretPIDTuning.TARGET_DEGREES = direction * 366;
            expect(rig.press(A) * direction > 0, "PIDF uses the short turn through zero");
            near(rig.tuning.angle, direction > 0 ? 354 : 6, "Display a wrapped encoder bearing");
            near(rig.tuning.target, direction > 0 ? 6 : 354, "Normalize a Panels target");
            rig.rawTicks += direction * 1024;
            near(rig.step(0), 0, "Wrapped target stops at alignment");
            expect(rig.tuning.status.equals("ON TARGET"), "Crossing zero completes alignment");
        }
        Rig rig = new Rig();
        rig.press(Y);
        TurretPIDTuning.TARGET_DEGREES = 360;
        near(rig.press(A), 0, "360 degrees is straight ahead");
        near(rig.tuning.target, 0, "Display zero for 360 degrees");
        TurretPIDTuning.TARGET_DEGREES = 359;
        near(rig.step(0), 0, "Alignment tolerance spans zero");
        expect(rig.tuning.status.equals("ON TARGET"), "One degree left is within tolerance");
    }

    public static void main(String[] args) {
        buttonsAndZero();
        settingControls();
        motionAndFaults();
        wrappedMotion();
        defaults();
        System.out.println("Passed " + checks + " turret tuner checks.");
    }
}
