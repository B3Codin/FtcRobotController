package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

final class AutoGeometry {
    static final double MM_PER_INCH = 25.4;

    private AutoGeometry() {}

    /** Robot odometry for aim and handoff: Pedro +Y is arena +X, Pedro +X is arena -Y. */
    static Pose robotPoseMm(Pose pedroPose) {
        return new Pose(pedroPose.y() * MM_PER_INCH, -pedroPose.x() * MM_PER_INCH,
                AngleUnit.normalizeRadians(pedroPose.heading() - Math.PI / 2.0));
    }
}
