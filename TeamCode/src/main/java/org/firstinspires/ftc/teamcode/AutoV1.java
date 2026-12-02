package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoV1", group = "Autonomous")
public class AutoV1 extends LinearOpMode {
    private static final double MM_PER_INCH = 25.4;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPos = poseFactory.of(58.8, 7.8, 90);
    private final Pose leave = poseFactory.of(58.8, 20, 90);

    // Same field origin, with +X forward/up-field and +Y left.
    // Pedro +Y becomes +X; Pedro +X becomes -Y.
    private final double startXmm = startPos.y() * MM_PER_INCH;  // 198.12 mm
    private final double startYmm = -startPos.x() * MM_PER_INCH; // -1493.52 mm

    public Command autoRoutine() {
        return sequential(follow(follower, leave()));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        try {
            // This also initializes Pinpoint. Keep Pedro's path frame in inches;
            // reportPosition converts its live odometry into the requested frame.
            follower.setPose(startPos);
            telemetry.setCaptionValueSeparator(": ");

            while (opModeInInit()) {
                follower.update();
                reportPosition();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            schedule(autoRoutine());

            while (opModeIsActive()) {
                // The follower refreshes the shared Pinpoint localizer each loop.
                follower.update();
                Scheduler.execute();
                reportPosition();
                idle();
            }
        } finally {
            follower.stop();
            Scheduler.reset();
        }
    }

    public Path leave() {
        return Paths.line(startPos, leave).linear(startPos, leave);
    }

    private void reportPosition() {
        Pose pose = follower.pose();
        double xMm = startXmm + (pose.y() - startPos.y()) * MM_PER_INCH;
        double yMm = startYmm - (pose.x() - startPos.x()) * MM_PER_INCH;
        // Rotate heading with the axes: Pedro 90 degrees is forward (0 degrees).
        double headingDeg = AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading()) - 90.0);

        telemetry.addData("Position", "(%.2fmm, %.2fmm, %.2fdeg)", xMm, yMm, headingDeg);
        telemetry.update();
    }
}
