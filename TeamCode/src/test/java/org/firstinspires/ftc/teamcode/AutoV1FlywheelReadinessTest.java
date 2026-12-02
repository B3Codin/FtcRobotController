package org.firstinspires.ftc.teamcode;

/** Simulated encoder samples verify that spin-up/noise cannot release the blocker early. */
public final class AutoV1FlywheelReadinessTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static boolean sample(AutoV1.FlywheelReadiness ready, double now, double front, double back) {
        return ready.update(now, front, back, -965, -1875, 75, 100, 0.25);
    }

    public static void main(String[] args) {
        AutoV1.FlywheelReadiness ready = new AutoV1.FlywheelReadiness();
        expect(!sample(ready, 0, 0, 0), "Stopped wheels cannot open the blocker");
        expect(!sample(ready, 1, -965, -1500), "Front ready alone is insufficient");
        expect(!sample(ready, 2, -700, -1875), "Back ready alone is insufficient");
        expect(!sample(ready, 3, -965, -1875), "A single at-speed sample starts the hold");
        expect(!sample(ready, 3.24, -965, -1875), "Full hold must elapse");
        expect(sample(ready, 3.25, -965, -1875), "Both signed target speeds held for 0.25 s release");

        ready.reset();
        expect(!sample(ready, 4, -965, -1875), "Each shot requires a fresh readiness check");
        expect(!sample(ready, 4.20, -965, -1774), "Back-wheel speed dip resets the hold");
        expect(!sample(ready, 4.25, -965, -1875), "Recovery does not reuse time before the dip");
        expect(!sample(ready, 4.49, -965, -1875), "Wait through the new hold interval");
        expect(sample(ready, 4.50, -965, -1875), "Recovered speeds eventually release");
        expect(!sample(ready, 5, -1041, -1875), "Excess front RPM also resets readiness");

        expect(!sample(ready, 6, -890, -1775), "Inclusive lower-speed tolerance boundary starts hold");
        expect(sample(ready, 6.25, -1040, -1975), "Both upper-speed tolerance boundaries are valid");

        double[][] invalidSamples = {
                {0, -1875}, {-965, 0}, {965, -1875}, {-965, 1875},
                {Double.NaN, -1875}, {-965, Double.NaN},
                {Double.POSITIVE_INFINITY, -1875}, {-965, Double.NEGATIVE_INFINITY}
        };
        for (double[] values : invalidSamples) {
            expect(!sample(ready, 7, values[0], values[1]), "Invalid or wrong-direction encoder sample blocks");
            expect(!sample(ready, 8, -965, -1875), "Valid read after a bad sample restarts hold");
            expect(sample(ready, 8.25, -965, -1875), "Valid samples can recover readiness");
        }

        expect(!ready.update(9, 0, -1875, 0, -1875, 75, 100, 0), "A disabled target is never ready");
        expect(!ready.update(9, -965, -1875, Double.NaN, -1875, 75, 100, 0), "Invalid target blocks");
        expect(!ready.update(9, 965, 1875, -965, -1875, 5000, 5000, 0),
                "Wide tolerances cannot accept reversed wheels");
        expect(!ready.update(9, -965, -1875, -965, -1875, -1, 100, 0), "Negative tolerance blocks");
        expect(!ready.update(9, -965, -1875, -965, -1875, 75, Double.NaN, 0), "Invalid tolerance blocks");
        expect(!ready.update(9, -965, -1875, -965, -1875, 75, 100, -1), "Negative hold blocks");
        expect(!ready.update(9, -965, -1875, -965, -1875, 75, 100, Double.NaN), "Invalid hold blocks");
        expect(ready.update(10, -965, -1875, -965, -1875, 0, 0, 0),
                "Zero hold and zero tolerance allow exact target readings immediately");
        System.out.println("Passed " + checks + " AutoV1 flywheel readiness checks.");
    }
}
