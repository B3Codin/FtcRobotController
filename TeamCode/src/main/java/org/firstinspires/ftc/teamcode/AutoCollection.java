package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Shared arrival-based collection window for autonomous paths. */
final class AutoCollection {
    private static final double ENDPOINT_TOLERANCE_INCHES = 6.0;

    private AutoCollection() {
    }

    /** Keep collecting after arrival, then stop even if the follower is still busy. */
    static Command followAndCollect(Follower follower, Path path, double collectionSeconds) {
        ElapsedTime clock = new ElapsedTime();
        CollectionTimeout timeout = new CollectionTimeout(collectionSeconds);
        return Command.build()
                .setStart(() -> {
                    timeout.reset();
                    clock.reset();
                    follower.follow(path);
                })
                .setDone(() -> timeout.update(clock.seconds(), follower.atParametricEnd(),
                        follower.distanceToEndpoint()))
                .setEnd(condition -> follower.stop());
    }

    /** Latch arrival so endpoint correction or bouncing cannot extend collection. */
    static final class CollectionTimeout {
        private final double collectionSeconds;
        private double arrivedAt = Double.NaN;

        CollectionTimeout(double collectionSeconds) {
            if (!Double.isFinite(collectionSeconds) || collectionSeconds < 0.0) {
                throw new IllegalArgumentException("Collection duration must be finite and nonnegative.");
            }
            this.collectionSeconds = collectionSeconds;
        }

        void reset() {
            arrivedAt = Double.NaN;
        }

        boolean update(double now, boolean atParametricEnd, double distanceInches) {
            if (Double.isNaN(arrivedAt) && (atParametricEnd
                    || distanceInches <= ENDPOINT_TOLERANCE_INCHES)) {
                arrivedAt = now;
            }
            return !Double.isNaN(arrivedAt) && now - arrivedAt >= collectionSeconds;
        }
    }
}
