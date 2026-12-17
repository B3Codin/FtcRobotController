package org.firstinspires.ftc.teamcode.hive;

import org.firstinspires.ftc.teamcode.hive.HiveSolver.Pose;

import static java.lang.Math.*;

/** Plain JVM checks. No camera, Android, or robot SDK needed. */
public final class HiveLocalizationChecks {
    private static int checks;
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
        checks++;
    }

    private static void near(double a, double b) {
        check(abs(a-b) < 1e-7, a + " != " + b);
    }

    // Forward simulation of a level robot expressed in the tilted tag frame.
    private static HiveSolver frame(double x, double degrees, double heading, boolean blue, int... ids) {
        double t = toRadians(degrees), h = HiveSolver.H;
        double rawX = cos(t)*x + sin(t)*h, rawZ = h + sin(t)*x - cos(t)*h;
        // Extract ZYX Euler angles from Ry(-t) Rz(heading).
        double yaw = atan2(sin(heading), cos(t)*cos(heading));
        double pitch = -asin(sin(t)*cos(heading));
        double roll = atan2(-sin(t)*sin(heading), cos(t));
        return HiveSolver.solve(rawX, -17, rawZ, yaw, pitch, roll, blue, ids, ids.length);
    }

    private static void geometry() {
        for (boolean blue : new boolean[]{false,true}) {
            for (int tilt : new int[]{-35,-30,-20,0,20,30,35}) {
                int first = blue ? (tilt > 0 ? 42 : 38) : (tilt > 0 ? 30 : 34);
                for (double x : new double[]{-60,-12,12,48}) {
                    for (int hdg = -180; hdg < 180; hdg += 15) {
                        double yaw = toRadians(hdg);
                        HiveSolver result = frame(x, tilt, yaw, blue, first, first+1);
                        check(result.selected != null, "No solution: " + result.reason);
                        near(result.selected.pose.x, x);
                        near(result.selected.pose.y, -17);
                        near(HiveSolver.wrap(result.selected.pose.heading-yaw), 0);
                        near(result.selected.tilt, toRadians(tilt));
                        check(result.eligible == (abs(tilt)>23), "Gate: " + result.reason);
                    }
                }
            }
        }
        check(!frame(48,30,0,false,30).eligible, "Single tag");
        check(!frame(48,30,0,false,30,30).eligible, "Duplicate tag");
        check(!frame(48,30,0,false,30,34).eligible, "Mixed banks");
        check(!frame(48,30,0,false,34,35).eligible, "Lower bank");
        check(!frame(48,30,0,true,30,31).eligible, "Wrong alliance");
        check(!frame(74,30,0,false,30,31).eligible, "Field boundary");
        check(frame(1,30,0,false,30,31).selected == null, "Ambiguous");
        check(frame(48,42,0,false,30,31).selected == null, "Impossible angle");
        check(HiveSolver.solve(1,0,20,0,0,0,false,new int[0],0).plus == null, "No root");
        check(HiveSolver.solve(48,0,0,0,0,0.3,false,new int[0],0).selected == null, "Tilted base");
        check(HiveSolver.solve(48,0,0,Double.NaN,0,0,false,new int[0],0).selected == null, "NaN");
    }

    private static void fusion() {
        HiveFusion f = new HiveFusion();
        long ms = 1_000_000L;
        f.record(0, new Pose(100, 10, 0));
        f.record(100*ms, new Pose(104, 10, 0));
        f.observe(-ms, new Pose(0,0,0),4,1);
        check(!f.initialized(), "No extrapolation");
        f.observe(50*ms, new Pose(20,30,PI/2),4,1);
        near(f.pinpoint().x,20);
        near(f.fused().y,32);
        f.record(200*ms, new Pose(108,10,0));
        f.observe(150*ms, new Pose(20,34,PI/2),4,1);
        near(f.fused().y,36); // two inches of additional travel after exposure
        f.observe(150*ms, new Pose(20,32,PI/2),4,1);
        f.observe(160*ms, new Pose(-48,0,0),4,1);
        check(f.corrections == 1, "Duplicate or jump accepted");
        f.observe(200*ms, new Pose(20,33,PI/2),4,1);
        check(f.fused().y < 36 && f.fused().y > 33, "Partial correction");
        near(f.pinpoint().y,36);
        f.record(2000*ms, new Pose(109,10,0));
        f.observe(300*ms, new Pose(20,33,PI/2),4,1);
        check(f.corrections == 2, "Expired history");

        HiveFusion turn = new HiveFusion();
        turn.record(0, new Pose(0,0,toRadians(179)));
        turn.record(100*ms, new Pose(0,0,toRadians(-179)));
        turn.observe(50*ms, new Pose(0,0,PI),4,1);
        near(turn.fused().heading, toRadians(-179));
        turn.observe(100*ms, new Pose(0,0,toRadians(179)),4,1);
        check(turn.corrections == 1 && abs(turn.fused().heading) > 3, "Heading crossing");
    }

    public static void main(String[] args) {
        geometry();
        fusion();
        System.out.println("Passed " + checks + " HIVE localization checks.");
    }
}
