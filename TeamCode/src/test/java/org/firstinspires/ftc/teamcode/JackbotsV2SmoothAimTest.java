package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.JackbotsTeleOpv2.OdometryHealth.READY;

/** Inertial/delayed actuator simulations are regression checks, not substitutes for robot tuning. */
public final class JackbotsV2SmoothAimTest {
    private static int checks;
    private static final double DT = 0.02;
    private static final double TICKS_PER_DEGREE = 8192.0 * 3.75 / 360;
    private static final TurretAimController.Settings SMOOTH = new TurretAimController.Settings(
            JackbotsTeleOpv2.SmoothTurretController.DEFAULT_P, 0,
            JackbotsTeleOpv2.SmoothTurretController.DEFAULT_D, 0.08, 0,
            JackbotsTeleOpv2.SmoothTurretController.DEFAULT_MAX_POWER, 0.2, 1, 360, 2);
    private static final TurretAimController.Settings OLD = new TurretAimController.Settings(
            0.005, 0, 0, 0.08, 0.2, 1, 0.2, 1, 360, 2);

    private static void expect(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }

    private static final class Plant {
        double angle, speed;
        final double[] delayedPower;
        final double timeConstant;
        final double staticThreshold;
        int cursor;

        Plant(double angle, int delaySteps, double timeConstant, double staticThreshold) {
            this.angle = angle;
            delayedPower = new double[delaySteps];
            this.timeConstant = timeConstant;
            this.staticThreshold = staticThreshold;
        }

        void step(double command) {
            double power = delayedPower[cursor];
            delayedPower[cursor] = command;
            cursor = (cursor + 1) % delayedPower.length;
            double threshold = Math.abs(speed) < 3 ? staticThreshold : 0.08;
            double wantedSpeed = Math.abs(power) >= threshold
                    ? Math.signum(power) * Math.max(0, Math.abs(power) - 0.08) * 1000 : 0;
            speed += DT / (timeConstant + DT) * (wantedSpeed - speed);
            angle += speed * DT;
        }
    }

    private static double stationary(boolean legacy, int delay, double inertia, double breakaway) {
        Plant plant = new Plant(82, delay, inertia, breakaway);
        TurretAimController old = new TurretAimController(false, false, false);
        JackbotsTeleOpv2.SmoothTurretController controller = new JackbotsTeleOpv2.SmoothTurretController();
        double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY, maxError = 0;
        int boosts = 0, coasts = 0;
        for (int i = 0; i < 800; i++) {
            long ticks = Math.round(plant.angle * TICKS_PER_DEGREE);
            double target = 72 + 0.04 * Math.sin(i * 0.2); // Comparable to the logged stationary target noise.
            double power = legacy
                    ? old.update(plant.angle, ticks, i * DT, false, false, false, false, false, OLD, true, target)
                    : controller.update(plant.angle, ticks, i * DT, false, false, SMOOTH, true, READY, target);
            if (!legacy) {
                expect(!controller.getState().contains("FAULT"), "Delayed plant does not fault: " + controller.getState());
                expect(Math.abs(power) <= SMOOTH.maxPower, "Automatic output remains capped");
                if (controller.phase.equals("BREAKAWAY")) boosts++;
                if (controller.phase.equals("COAST")) coasts++;
            }
            plant.step(power);
            if (i >= 400) {
                min = Math.min(min, plant.angle);
                max = Math.max(max, plant.angle);
                maxError = Math.max(maxError, Math.abs(plant.angle - target));
            }
        }
        System.out.println((legacy ? "Legacy" : "Smooth") + " delay=" + delay * DT + " inertia=" + inertia
                + " threshold=" + breakaway + " settled sweep=" + (max - min) + " max error=" + maxError);
        if (!legacy) {
            expect(boosts > 0, "Stationary correction uses breakaway power");
            expect(coasts > 0, "Fast approach enters coast before target");
            expect(maxError < 3.5, "Stationary target settles near tolerance; error=" + maxError);
            expect(max - min < 4, "No sustained large head-shaking cycle; sweep=" + (max - min));
        }
        return max - min;
    }

    private static void pauseAndResume() {
        Plant plant = new Plant(0, 3, 0.04, 0.15);
        JackbotsTeleOpv2.SmoothTurretController controller = new JackbotsTeleOpv2.SmoothTurretController();
        for (int i = 0; i < 1100; i++) {
            double seconds = i * DT;
            double target = seconds < 2 ? 0 : seconds < 8 ? 9.225 : seconds < 13 ? 9.225 + (seconds - 8) * 4 : 29.225;
            double power = controller.update(plant.angle, Math.round(plant.angle * TICKS_PER_DEGREE), seconds,
                    false, false, SMOOTH, true, READY, target);
            expect(!controller.getState().contains("FAULT"), "Pause/resume/moving target remains healthy");
            plant.step(power);
            if (seconds > 5 && seconds < 8 || seconds > 17) {
                expect(Math.abs(plant.angle - target) < 3.5, "New target converges after sitting still");
            }
        }
    }

    private static void settlingAfterDrive() {
        // Starting errors from pauses in the latest robot log. Give the correction time to
        // reach the target, then require it to remain settled for the rest of the simulation.
        double[] errors = {2.3, -20.6, 27.7, -44.4};
        for (double error : errors) {
            Plant plant = new Plant(0, 3, 0.04, 0.17);
            JackbotsTeleOpv2.SmoothTurretController controller = new JackbotsTeleOpv2.SmoothTurretController();
            double power = 0;
            double settledSince = Double.NaN;
            boolean sawFinePulse = false;
            for (int i = 0; i < 150; i++) {
                double time = i * DT;
                if (i % 2 == 0) {
                    power = controller.update(plant.angle, Math.round(plant.angle * TICKS_PER_DEGREE), time,
                            false, false, SMOOTH, true, READY, error);
                    expect(!controller.getState().contains("FAULT"), "Post-drive correction stays active");
                    if (controller.phase.equals("BREAKAWAY") && Math.abs(power) < 0.18) sawFinePulse = true;
                }
                plant.step(power);
                if (Math.abs(plant.angle - error) <= 2.75 && Math.abs(plant.speed) <= 5 && power == 0) {
                    if (Double.isNaN(settledSince)) settledSince = time;
                } else settledSince = Double.NaN;
            }
            System.out.println("Simulated " + error + " degree correction settled at " + settledSince + " s");
            expect(settledSince < 1.4, "Delayed plant settles quickly after the chassis stops");
            if (error == errors[0]) expect(sawFinePulse, "Small error starts with a gentler pulse");
        }
    }

    private static void directionGuard() {
        JackbotsTeleOpv2.SmoothTurretController controller = new JackbotsTeleOpv2.SmoothTurretController();
        // The robot log showed negative power and forward progress, then latched a direction
        // fault between samples. Include a small reverse excursion between those samples.
        double[] times = {0, 0.08, 0.17, 0.23, 0.32, 0.39, 0.46, 0.54, 0.57, 0.63};
        int[] ticks = {-4378, -4669, -4938, -5045, -5205, -5414, -5751, -6235, -6227, -6324};
        double[] targets = {-4.12, -8.51, -13.25, -15.74, -21.38, -24.37, -26.14, -27.94, -29, -30.4};
        double power = 0;
        for (int i = 0; i < times.length; i++) {
            double angle = 44.85457539273648 + (ticks[i] + 1292) / TICKS_PER_DEGREE;
            power = controller.update(angle, ticks[i], times[i], false, false, SMOOTH, true, READY, targets[i]);
            expect(!controller.getState().contains("FAULT"), "Brief recoil does not latch a direction fault");
        }
        expect(power < 0, "Aiming is still active after the recorded drive segment");

        for (int sign : new int[] {-1, 1}) {
            controller = new JackbotsTeleOpv2.SmoothTurretController();
            double target = sign * 25;
            controller.update(0, 0, 0, false, false, SMOOTH, true, READY, target);
            controller.update(sign * 4, sign * 341, 0.20, false, false, SMOOTH, true, READY, target);
            // A displacement beyond the one-degree threshold still gets time to recover.
            double recoilPower = controller.update(sign * 2.95, sign * 252, 0.32,
                    false, false, SMOOTH, true, READY, target);
            expect(!controller.getState().contains("FAULT"), "Short recoil has time to settle");
            expect(recoilPower * sign > 0, "Low-speed recoil leaves the direction guard under power");
            expect(controller.update(sign * 1.5, sign * 128, 0.40, false, false, SMOOTH, true, READY, target) == 0,
                    "Sustained reverse encoder motion cuts power");
            expect(controller.getState().contains("Encoder direction"), "Both directions retain protection");
        }
    }

    private static void safetyAndPulseTiming() {
        JackbotsTeleOpv2.SmoothTurretController controller = new JackbotsTeleOpv2.SmoothTurretController();
        double pulseStarted = Double.NaN;
        int pulses = 0;
        for (int i = 0; i < 80; i++) {
            double time = i * DT;
            controller.update(0, 0, time, false, false, SMOOTH, true, READY, 9.225);
            if (controller.phase.equals("BREAKAWAY")) {
                if (Double.isNaN(pulseStarted)) { pulseStarted = time; pulses++; }
                expect(time - pulseStarted <= 0.06 + 1e-9, "Boost is bounded even with a frozen encoder");
            } else pulseStarted = Double.NaN;
        }
        expect(pulses >= 2, "Low-speed retries can overcome starting friction");
        expect(controller.getState().contains("No turret movement"), "Repeated pulses cannot bypass stall latch");
        expect(controller.update(0, 0, 3, false, false, SMOOTH, true, READY, -30) == 0,
                "Changing targets cannot silently reset a jam");

        controller = new JackbotsTeleOpv2.SmoothTurretController();
        controller.update(0, 0, 0, false, false, SMOOTH, true, READY, 30);
        controller.update(8, Math.round(8 * TICKS_PER_DEGREE), 0.06, false, false, SMOOTH, true, READY, 13);
        expect(controller.phase.equals("COAST"), "Measured fast approach starts coasting early");
        expect(controller.update(12, Math.round(12 * TICKS_PER_DEGREE), 0.08,
                false, false, SMOOTH, true, READY, 8) == 0, "Overshoot does not immediately command reverse power");
        expect(controller.phase.equals("COAST"), "Reversal waits for existing motion to settle");

        controller = new JackbotsTeleOpv2.SmoothTurretController();
        TurretAimController.Settings invalid = new TurretAimController.Settings(0.005, 0, Double.NaN, 0.08, 0, 0.35, 0.2, 1, 360, 2);
        expect(controller.update(0, 0, 0, true, false, invalid, false, READY, 0) == 0,
                "Invalid settings cannot energize manual or automatic movement");
    }

    public static void main(String[] args) {
        double legacySweep = stationary(true, 3, 0.04, 0.15);
        double smoothSweep = stationary(false, 3, 0.04, 0.15);
        expect(smoothSweep < legacySweep, "New approach reduces hunting in the same delayed plant");
        stationary(false, 2, 0.03, 0.14);
        stationary(false, 4, 0.05, 0.17);
        pauseAndResume();
        settlingAfterDrive();
        directionGuard();
        safetyAndPulseTiming();
        System.out.println("Passed " + checks + " v2 smooth aiming checks.");
    }
}
