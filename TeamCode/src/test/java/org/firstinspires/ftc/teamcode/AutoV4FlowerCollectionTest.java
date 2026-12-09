package org.firstinspires.ftc.teamcode;

/** Simulated arrival/contact checks for the bounded pollen collection window. */
public final class AutoV4FlowerCollectionTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        AutoCollection.CollectionTimeout timeout = new AutoCollection.CollectionTimeout(2.5);
        expect(!timeout.update(0, false, 40), "Travel does not start the collection timer");
        expect(!timeout.update(10, false, 6.01), "Travel time outside six inches cannot end collection");
        expect(!timeout.update(11, true, 0.5), "Arrival starts a full collection window");
        expect(!timeout.update(13.499, true, 0), "Do not leave before 2.5 seconds");
        expect(timeout.update(13.5, true, 0), "Normal arrival leaves after exactly 2.5 seconds");

        timeout.reset();
        expect(!timeout.update(20, false, 8), "A new run does not reuse the old deadline");
        expect(!timeout.update(21, false, 6), "Exactly six inches starts the fallback timer");
        expect(!timeout.update(23.499, false, 5.8), "Contact still allows the full collection time");
        expect(timeout.update(23.5, false, 5.8), "Leave even if Pedro never reports path completion");

        timeout.reset();
        expect(!timeout.update(30, false, 5.9), "Near-endpoint arrival is latched");
        expect(!timeout.update(31, false, 6.5), "Bounce does not finish collection early");
        expect(timeout.update(32.5, false, 6.5), "Bounce cannot restart or extend the deadline");
        expect(timeout.update(34, false, 7), "A delayed scheduler loop still advances");

        timeout.reset();
        expect(!timeout.update(40, false, Double.NaN), "Invalid distance alone is not arrival");
        expect(!timeout.update(50, false, Double.POSITIVE_INFINITY), "Unknown distance is not arrival");
        expect(!timeout.update(51, true, 7), "Pedro completion can also start the collection window");
        expect(timeout.update(53.5, false, 7), "Losing completion does not extend the deadline");

        for (double seconds : new double[] {0.5, 1.0, 3.0}) {
            timeout = new AutoCollection.CollectionTimeout(seconds);
            expect(!timeout.update(0, false, 40), "Travel does not start collection");
            expect(!timeout.update(60, false, 6.01), "Travel can exceed the collection duration");
            expect(!timeout.update(61, false, 6), "Contact starts the allocated collection window");
            expect(!timeout.update(61 + seconds - 0.001, false, 5.8),
                    "Collection must last the full allocated duration");
            expect(timeout.update(61 + seconds, false, 6.5),
                    "Contact and bounce cannot extend the allocated duration");
            timeout.reset();
            expect(!timeout.update(70, true, 7), "A new path gets a fresh collection window");
            expect(timeout.update(70 + seconds, true, 0),
                    "Normal completion also uses the allocated duration");
        }
        System.out.println("Passed " + checks + " autonomous collection timeout checks.");
    }
}
