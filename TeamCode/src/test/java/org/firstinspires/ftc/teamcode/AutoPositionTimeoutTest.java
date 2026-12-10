package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Observe follower completion without confusing elapsed holding time with a path timeout. */
public final class AutoPositionTimeoutTest {
    private static int checks;

    private static void expect(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }

    private static final class FakeForesight extends Foresight {
        boolean busy, expired, settled;
        FakeForesight() {
            super(new ForesightConfig(c -> {
                c.naturalForwardDeceleration.set(1.0);
                c.naturalStrafeDeceleration.set(1.0);
            }));
        }
        @Override public boolean isBusy() { return busy; }
        @Override public boolean timeoutCondition() { return expired; }
        @Override public boolean headingCondition() { return settled; }
        @Override public boolean translationalCondition() { return settled; }
        @Override public boolean velocityCondition() { return settled; }
    }

    private static final class FakeFollower extends Follower {
        final FakeForesight foresight;
        Path path;
        boolean active, holding, nextBusy;
        int updates;

        FakeFollower(FakeForesight algorithm) {
            super(null, null, algorithm);
            foresight = algorithm;
        }

        @Override public Path currentPath() { return path; }
        @Override public boolean following() { return active; }
        @Override public boolean holding() { return holding; }
        @Override public void update() { updates++; foresight.busy = nextBusy; }

        void newPath() {
            path = Paths.line(new Pose(0, 0, 0), new Pose(10, 0, 0));
            active = true;
            holding = false;
            nextBusy = foresight.busy = true;
            foresight.expired = foresight.settled = false;
        }
    }

    public static void main(String[] args) {
        AutoTelemetry.PathTimeout timeout = new AutoTelemetry.PathTimeout();
        FakeForesight algorithm = new FakeForesight();
        FakeFollower follower = new FakeFollower(algorithm);
        timeout.updateFollower(follower);
        expect(!timeout.timedOut(), "INIT cannot report a path timeout");

        follower.newPath();
        timeout.updateFollower(follower);
        expect(!timeout.timedOut(), "Travel alone is not a timeout");
        follower.path = null;
        follower.active = false;
        follower.holding = true;
        algorithm.expired = true;
        follower.nextBusy = false;
        timeout.updateFollower(follower);
        expect(timeout.timedOut(), "Endpoint correction that expires is reported");
        algorithm.expired = false;
        algorithm.settled = true;
        timeout.updateFollower(follower);
        expect(timeout.timedOut(), "Timeout remains visible after later recovery");

        follower.newPath();
        timeout.observePath(follower);
        expect(!timeout.timedOut(), "Starting the next path clears the flag immediately");
        follower.nextBusy = false;
        algorithm.settled = true;
        timeout.updateFollower(follower);
        expect(!timeout.timedOut(), "Successful endpoint arrival is not a timeout");
        algorithm.expired = true;
        algorithm.settled = false;
        timeout.updateFollower(follower);
        expect(!timeout.timedOut(), "Time passing after success cannot create a timeout");

        follower.newPath();
        algorithm.expired = algorithm.settled = true;
        follower.nextBusy = false;
        timeout.updateFollower(follower);
        expect(!timeout.timedOut(), "Settled pose at the deadline does not report failure");
        expect(follower.updates == 7, "Monitoring performs exactly one follower update per loop");
        System.out.println("Passed " + checks + " autonomous position timeout checks.");
    }
}
