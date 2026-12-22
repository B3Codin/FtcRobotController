package org.firstinspires.ftc.teamcode.hive;

import org.firstinspires.ftc.teamcode.hive.HiveSolver.Pose;

import java.util.ArrayDeque;

import static java.lang.Math.*;
import static org.firstinspires.ftc.teamcode.hive.HiveSolver.wrap;

/**
 * Experimental three-state EKF. All sensor poses use inches and CCW radians.
 * The filter stays at the last accepted exposure. Projecting from there to the
 * latest Pinpoint reading replays the net rigid motion without resetting the device.
 */
final class HiveFusion {
    private static final long HISTORY_NS = 1_000_000_000L;
    private static final double BASE_XY_SIGMA = 1.5;
    private static final double BASE_HEADING_SIGMA = toRadians(4);
    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private Sample origin, last;
    private Pose initial, estimate;
    private final double[][] p = new double[3][3];
    int corrections;

    private static final class Sample {
        final long time;
        final Pose pose;
        final double travel, turn;

        Sample(long time, Pose pose, Sample prev) {
            this.time = time;
            this.pose = pose;
            travel = prev == null ? 0 : prev.travel + hypot(pose.x-prev.pose.x, pose.y-prev.pose.y);
            turn = prev == null ? 0 : prev.turn + abs(wrap(pose.heading-prev.pose.heading));
        }
    }

    void record(long now, Pose odo) {
        Sample prev = history.peekLast();
        if (prev != null && now <= prev.time) return;
        history.addLast(new Sample(now, odo, prev));
        while (history.getFirst().time < now - HISTORY_NS) history.removeFirst();
    }

    private Sample at(long time) {
        Sample prev = null;
        for (Sample next : history) {
            if (next.time == time) return next;
            if (next.time > time) {
                if (prev == null) return null;
                double t = (double) (time-prev.time) / (next.time-prev.time);
                Pose a = prev.pose, b = next.pose;
                return new Sample(time, new Pose(a.x+t*(b.x-a.x), a.y+t*(b.y-a.y),
                        wrap(a.heading+t*wrap(b.heading-a.heading))), prev);
            }
            prev = next;
        }
        return null;
    }

    // Map an arbitrary Pinpoint origin and heading into the flat map's field frame.
    private static Pose project(Pose field, Pose from, Pose to) {
        double angle = field.heading - from.heading;
        double dx = to.x - from.x, dy = to.y - from.y;
        return new Pose(field.x + dx*cos(angle) - dy*sin(angle),
                field.y + dx*sin(angle) + dy*cos(angle), wrap(to.heading + angle));
    }

    boolean initialized() { return last != null; }
    Pose pinpoint() { return project(initial, origin.pose, history.getLast().pose); }
    Pose fused() { return project(estimate, last.pose, history.getLast().pose); }

    // TeleOp already has an alliance-relative start or autonomous handoff. Give it the
    // weight of one close four-tag fix, so even the first camera frame faces the jump gate.
    void seedFromOdometry() {
        Sample sample = history.getLast();
        initialize(sample, sample.pose, pow(BASE_XY_SIGMA, 2), pow(BASE_HEADING_SIGMA, 2));
    }

    private void initialize(Sample sample, Pose pose, double xyVar, double headingVar) {
        origin = last = sample;
        initial = estimate = pose;
        p[0][0] = p[1][1] = xyVar;
        p[2][2] = headingVar;
    }

    String observe(long exposure, Pose vision, int tags, double distanceMeters) {
        if (last != null && exposure <= last.time) return "Out-of-order exposure";
        Sample sample = at(exposure);
        if (sample == null) return "Waiting for odometry history";

        // Starting assumptions for bench tests. Calibrate with stationary field data.
        double scale = max(1, distanceMeters / 2.0) * sqrt(4.0 / tags);
        double xyVar = pow(BASE_XY_SIGMA * scale, 2), headingVar = pow(BASE_HEADING_SIGMA * scale, 2);
        if (last == null) {
            initialize(sample, vision, xyVar, headingVar);
            return "Aligned in software";
        }
        Pose prediction = project(estimate, last.pose, sample.pose);
        if (hypot(vision.x-prediction.x, vision.y-prediction.y) > 15
                || abs(wrap(vision.heading-prediction.heading)) > toRadians(25)) {
            return "Jump > 15 in or 25 deg";
        }

        // F P F' + Q. A heading error changes field displacement by (-dy, dx).
        double dx = prediction.x - estimate.x, dy = prediction.y - estimate.y;
        double inches = sample.travel - last.travel, turn = sample.turn - last.turn;
        double seconds = (exposure - last.time) * 1e-9;
        double q = 0.01*seconds + 0.02*inches + 0.05*turn;
        double qHeading = pow(toRadians(1), 2) * (0.03*seconds + 0.01*inches + 0.25*turn);
        double xh = p[0][2], yh = p[1][2], hh = p[2][2];
        p[0][0] += -2*dy*xh + dy*dy*hh + q;
        p[1][1] +=  2*dx*yh + dx*dx*hh + q;
        p[0][1] = p[1][0] = p[0][1] + dx*xh - dy*yh - dx*dy*hh;
        p[0][2] = p[2][0] = xh - dy*hh;
        p[1][2] = p[2][1] = yh + dx*hh;
        p[2][2] += qHeading;

        // Scalar updates are equivalent to one vector update for diagonal measurement noise.
        double[] state = {prediction.x, prediction.y, prediction.heading};
        correct(state, 0, vision.x, xyVar);
        correct(state, 1, vision.y, xyVar);
        correct(state, 2, vision.heading, headingVar);
        estimate = new Pose(state[0], state[1], wrap(state[2]));
        last = sample;
        corrections++;
        return "Updated";
    }

    private void correct(double[] state, int axis, double measured, double variance) {
        double error = measured - state[axis];
        if (axis == 2) error = wrap(error);
        double[] column = p[axis].clone(); // P is symmetric
        double s = column[axis] + variance;
        for (int i = 0; i < 3; i++) {
            state[i] += column[i] * error / s;
            for (int j = 0; j < 3; j++) p[i][j] -= column[i] * column[j] / s;
        }
    }
}
