package org.firstinspires.ftc.teamcode.hive;

import static java.lang.Math.*;

/**
 * Flat-map MegaTag1 geometry. Positions are field-centered inches, angles are radians.
 * The pivot is parallel to field Y through (0, 0, H). Positive tilt lowers the +X end.
 * Reference geometry: BluePowerRobotics/Team19725_BIOBUZZ, OneMap_MT1Localizer.md.
 */
final class HiveSolver {
    static final double H = 43.95;
    private static final double MAX_TILT = toRadians(35);
    private static final double MAX_LEVEL_ERROR = toRadians(10);
    private static final double MIDDLE = toRadians(23);

    static double wrap(double a) {
        return atan2(sin(a), cos(a));
    }

    static final class Pose {
        final double x, y, heading;

        Pose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        boolean finite() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
        }
    }

    static final class Candidate {
        final Pose pose;
        final double tilt, levelError;

        Candidate(double x, double y, double bearing, double yaw, double pitch, double roll) {
            tilt = wrap(bearing - atan2(-H, x));
            // Rotate the forward and up columns of Rz(yaw) Ry(pitch) Rx(roll) about field Y.
            double fx = cos(yaw) * cos(pitch), fy = sin(yaw) * cos(pitch), fz = -sin(pitch);
            pose = new Pose(x, y, atan2(fy, cos(tilt) * fx + sin(tilt) * fz));
            double ux = cos(yaw) * sin(pitch) * cos(roll) + sin(yaw) * sin(roll);
            double uz = cos(pitch) * cos(roll);
            double correctedUpZ = cos(tilt) * uz - sin(tilt) * ux;
            levelError = acos(max(-1, min(1, correctedUpZ)));
        }

        boolean inRange() {
            return abs(tilt) <= MAX_TILT + 1e-9;
        }

        boolean feasible() {
            return inRange() && levelError <= MAX_LEVEL_ERROR;
        }
    }

    // A diagnostic pose is still useful while the HIVE moves. Only eligible poses enter fusion.
    final Candidate plus, minus, selected;
    final String reason;
    final boolean eligible;

    private HiveSolver(Candidate plus, Candidate minus, Candidate selected, String reason) {
        this.plus = plus;
        this.minus = minus;
        this.selected = selected;
        this.reason = reason;
        eligible = selected != null && reason.isEmpty();
    }

    static HiveSolver solve(double x, double y, double z, double yaw, double pitch, double roll,
                            boolean blue, int[] ids, int usedTags) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)
                || !Double.isFinite(yaw) || !Double.isFinite(pitch) || !Double.isFinite(roll)) {
            return new HiveSolver(null, null, null, "Non-finite MT1 pose");
        }
        // Rotation preserves distance to the pivot axis. Intersect that circle with Z = 0.
        double squared = x*x + z*(z - 2*H);
        if (squared < 0 || !Double.isFinite(squared)) {
            return new HiveSolver(null, null, null, "No floor intersection");
        }
        double d = sqrt(squared), bearing = atan2(z - H, x);
        Candidate a = new Candidate(d, y, bearing, yaw, pitch, roll);
        Candidate b = new Candidate(-d, y, bearing, yaw, pitch, roll);
        if (!a.feasible() && !b.feasible()) {
            return new HiveSolver(a, b, null, a.inRange() || b.inRange()
                    ? "Level error > 10 deg" : "Tilt outside +/-35 deg");
        }
        if (a.feasible() && b.feasible()) {
            return new HiveSolver(a, b, null, "Ambiguous / near pivot");
        }
        Candidate c = a.feasible() ? a : b;
        String reason = checkTags(c, blue, ids, usedTags);
        return new HiveSolver(a, b, c, reason);
    }

    private static String checkTags(Candidate c, boolean blue, int[] ids, int usedTags) {
        if (abs(c.pose.x) > 72 || abs(c.pose.y) > 72) return "Outside field";
        if (abs(c.tilt) <= MIDDLE) return "Middle tilt (<= 23 deg)";
        if (usedTags < 2 || ids.length < 2) return "Need 2+ mapped tags";
        int mask = 0;
        for (int id : ids) {
            int index = id - (blue ? 38 : 30);
            if (index < 0 || index >= 8) return "Wrong alliance ID";
            // Flat maps: red 30-33 and blue 42-45 are at negative field X.
            boolean negativeX = blue ? id >= 42 : id <= 33;
            if (negativeX != (c.tilt > 0)) return "Unexpected or mixed tag bank";
            mask |= 1 << index;
        }
        return Integer.bitCount(mask) >= usedTags ? "" : "Check tag count / IDs";
    }
}
