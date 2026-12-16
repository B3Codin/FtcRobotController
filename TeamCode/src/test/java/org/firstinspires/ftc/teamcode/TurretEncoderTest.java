package org.firstinspires.ftc.teamcode;

import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.function.Supplier;

/** Standalone checks for missing feedback, recovery, and driver STOP in every teleop. */
public final class TurretEncoderTest {
    private static int checks;
    private static final int ZERO = 10000;
    private static final TurretAimController.Settings SETTINGS = new TurretAimController.Settings(
            0.012, 0, 0, 0.03, 0, 0.35, 0.2, 0.35, 380, 2);

    private static void expect(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }

    private static void reads() {
        for (int ticks : new int[] {0, -12345, Integer.MIN_VALUE, Integer.MAX_VALUE}) {
            expect(TurretEncoder.read(() -> ticks, () -> false) == ticks,
                    "Preserve every signed count, including a genuine zero");
        }
        int driveUpdates = 0;
        for (int i = 0; i < 20; i++) {
            expect(TurretEncoder.read(() -> null, () -> false) == null,
                    "An invalid read returns unavailable without aborting INIT or RUN");
            driveUpdates++;
        }
        expect(driveUpdates == 20, "Other control work continues after repeated missing samples");
        expect(TurretEncoder.read(() -> 4321, () -> false) == 4321,
                "Read retries recover without restarting the OpMode");
        RuntimeException original = new IllegalArgumentException("Bad configuration");
        try {
            TurretEncoder.read(() -> { throw original; }, () -> false);
            throw new AssertionError("Unrelated errors must propagate");
        } catch (RuntimeException failure) {
            expect(failure == original, "Do not swallow unrelated programming errors");
        }
    }

    private static void expectStopped(Supplier<Integer> source, boolean[] stop) {
        boolean stopped = false, continued = false, cleanup = false;
        try {
            TurretEncoder.read(source, () -> stop[0]);
            continued = true;
        } catch (TurretEncoder.Stopped expected) {
            stopped = true;
        } finally {
            cleanup = true;
        }
        expect(stopped && !continued && cleanup, "Driver STOP still exits through actuator cleanup");
    }

    private static void stopRaces() {
        expectStopped(() -> { throw new AssertionError("I/O after STOP"); }, new boolean[] {true});
        for (Integer response : new Integer[] {null, 0, 42}) {
            boolean[] stop = {false};
            expectStopped(() -> { stop[0] = true; return response; }, stop);
        }
        try {
            expectStopped(() -> {
                Thread.currentThread().interrupt();
                return null;
            }, new boolean[] {false});
            expect(Thread.currentThread().isInterrupted(), "Preserve the SDK interrupt flag");
        } finally {
            Thread.interrupted();
        }
    }

    /** Adapt the production controllers' different historical gamepad layouts. */
    private static final class Rig {
        final String name;
        final Object turret;
        final Class<?> type;
        final boolean original, v2, v5;

        Rig(String name, Integer initialTicks) throws Exception {
            this.name = name;
            original = name.equals("JackbotsTeleOp");
            v2 = name.equals("JackbotsTeleOpv2");
            v5 = name.endsWith("V5");
            type = Class.forName("org.firstinspires.ftc.teamcode." + name + "$TurretTracking");
            Constructor<?> constructor = original ? type.getDeclaredConstructor(Integer.class, boolean.class)
                    : type.getDeclaredConstructor();
            constructor.setAccessible(true);
            turret = original ? constructor.newInstance(initialTicks, false) : constructor.newInstance();
            if (original && initialTicks != null) invoke("initSample", initialTicks, true);
            start(initialTicks);
        }

        Object invoke(String name, Object... arguments) throws Exception {
            for (Method method : type.getDeclaredMethods()) {
                if (method.getName().equals(name) && method.getParameterCount() == arguments.length) {
                    method.setAccessible(true);
                    return method.invoke(turret, arguments);
                }
            }
            throw new AssertionError("Missing method " + name);
        }

        void start(Integer ticks) throws Exception {
            if (original) invoke("onStart", false, false);
            else if (v2) invoke("onStart", ticks, true, 0.0, false);
            else invoke("onStart", ticks, 0.0, false, false);
        }

        @SuppressWarnings({"unchecked", "rawtypes"})
        double step(Integer ticks, double time, boolean manual, boolean zero,
                    TurretAimController.Settings settings) throws Exception {
            Object ready = original ? true : Enum.valueOf((Class) Class.forName(
                    "org.firstinspires.ftc.teamcode." + name + "$OdometryHealth"), "READY");
            Object result;
            if (original) result = invoke("update", ticks, time, ready, 45.0, zero, false, false, manual, settings);
            else if (v2) result = invoke("update", ticks, time, ready, 45.0, false, false, manual, settings);
            else if (v5) result = invoke("update", ticks, time, ready, 45.0, false, zero, false, manual, false, false, settings);
            else result = invoke("update", ticks, time, ready, 45.0, false, zero, false, manual, settings);
            return (double) result;
        }

        double step(Integer ticks, double time) throws Exception { return step(ticks, time, false, false, SETTINGS); }
        double angle() throws Exception { return (double) invoke("angleDegrees"); }
        String state() throws Exception { return (String) invoke("state"); }
        double velocity() throws Exception {
            Field field = type.getDeclaredField("controller");
            field.setAccessible(true);
            Object controller = field.get(turret);
            Method method = controller.getClass().getDeclaredMethod("getVelocity");
            method.setAccessible(true);
            return (double) method.invoke(controller);
        }
    }

    private static void teleops() throws Exception {
        String[] names = {"JackbotsTeleOp", "JackbotsTeleOpv2", "JackbotsTeleOpv3",
                "TeleBlueV4", "TeleRedV4", "TeleBlueV5", "TeleRedV5"};
        for (String name : names) {
            Rig rig = new Rig(name, ZERO);
            expect(rig.step(ZERO + 853, 0.02) > 0, name + ": aim initially runs");
            double angleBefore = rig.angle();
            for (int i = 1; i <= 20; i++) {
                expect(rig.step(null, i) == 0, name + ": turret output pauses on missing feedback");
            }
            expect(rig.state().contains("encoder"), name + ": telemetry explains the pause");
            expect(rig.angle() == angleBefore, name + ": invalid data cannot overwrite the last angle");
            double recoveredPower = rig.step(ZERO + 1707, 20.02);
            expect(recoveredPower > 0 && recoveredPower <= 1, name + ": aim resumes automatically");
            expect(Math.abs(rig.angle() - 20) < 0.02, name + ": recovery preserves the original zero");
            expect(rig.velocity() == 0, name + ": no recovery velocity spike from stale timing");
            expect(!rig.state().contains("FAULT"), name + ": outage time cannot create a stall fault");
            expect(rig.step(null, 21, true, false, SETTINGS) == 0,
                    name + ": manual turret power is also held during missing feedback");
            expect(rig.step(ZERO + 1707, 22, true, false, SETTINGS) > 0,
                    name + ": manual motion resumes with valid readings");

            Rig delayed = new Rig(name, null);
            expect(delayed.step(null, 0.1) == 0, name + ": START without feedback cannot invent a reference");
            delayed.start(ZERO);
            if (delayed.original) delayed.invoke("initSample", ZERO, true);
            expect(delayed.step(ZERO, 1) > 0, name + ": first valid sample permits delayed turret startup");

            Rig faulted = new Rig(name, ZERO);
            faulted.step(ZERO, 0.02);
            TurretAimController.Settings bad = new TurretAimController.Settings(
                    Double.NaN, 0, 0, 0, 0, 0.35, 0.2, 0.35, 380, 2);
            faulted.step(ZERO, 0.04, false, false, bad);
            expect(faulted.state().contains("FAULT"), name + ": invalid settings fault independently");
            faulted.step(null, 1);
            expect(faulted.step(ZERO, 2) == 0 && faulted.state().contains("FAULT"),
                    name + ": encoder recovery cannot clear unrelated faults");
        }
    }

    private static void tuner() {
        TurretPIDTuning.TuningControl tuning = new TurretPIDTuning.TuningControl();
        tuning.zeroRequested = true;
        tuning.update(ZERO, 0);
        tuning.running = true;
        expect(tuning.update(ZERO, 0.02) > 0, "Tuner initially runs");
        expect(tuning.update(null, 2) == 0 && tuning.running, "Tuner pauses but retains the requested move");
        expect(tuning.update(ZERO + 853, 3) > 0, "Tuner resumes automatically");
        expect(Math.abs(tuning.angle - 10) < 0.02, "Tuner retains its physical zero");
    }

    private static void savedReferences() {
        JackbotsTeleOpv2.TurretTracking v2 = new JackbotsTeleOpv2.TurretTracking();
        v2.onStart(null, true, 30, false);
        v2.onStart(ZERO, true, 60, false);
        expect(v2.angleDegrees() == 30, "Delayed V2 reference uses the START bearing, not a later chassis pose");

        TeleBlueV5.TurretTracking v5 = new TeleBlueV5.TurretTracking();
        AutoTeleopState handoff = new AutoTeleopState(0, 0, 0, 25);
        v5.onStart(null, 0, false, false, false, handoff);
        expect(Double.isNaN(v5.angleDegrees()), "Missing START feedback cannot manufacture an encoder zero");
        v5.onStart(ZERO, 1, false, false, false, handoff);
        expect(v5.angleDegrees() == 25, "Delayed startup restores the saved turret angle");
        v5.update(null, 2, TeleBlueV5.OdometryHealth.READY, 60,
                false, true, false, false, false, false, SETTINGS);
        v5.update(ZERO + 853, 3, TeleBlueV5.OdometryHealth.READY, 60,
                false, true, false, false, false, false, SETTINGS);
        expect(Math.abs(v5.angleDegrees() - 35) < 0.02,
                "A zero button held during an outage cannot unexpectedly reset the recovered reference");
    }

    public static void main(String[] args) throws Exception {
        reads();
        stopRaces();
        teleops();
        tuner();
        savedReferences();
        System.out.println("TurretEncoderTest passed " + checks + " checks");
    }
}
