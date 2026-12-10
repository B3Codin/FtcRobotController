package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.AutoCollection.followAndCollect;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;
import java.util.List;

@Configurable
@Autonomous(name = "AutoV3", group = "Autonomous")
public class AutoV3 extends LinearOpMode {
    // Seconds; adjustable here or in Panels under AutoV3. Read once per shot.
    // Maximum aiming time; finish early when the turret reaches its angle tolerance.
    public static volatile double AIM_TIMEOUT_SECONDS = 2.0;
    public static volatile double BLOCKER_TIME_SECONDS = 1.0;
    // Front RPM and the back distance equation are adjustable in Panels under FlywheelSpeed.
    // Both encoder speeds must stay within these RPM tolerances before opening.
    public static volatile double FLY_FRONT_READY_TOLERANCE_RPM = 75;
    public static volatile double FLY_BACK_READY_TOLERANCE_RPM = 100;
    public static volatile double FLYWHEEL_READY_HOLD_SECONDS = 0.25;

    private static final double BLOCK_CLOSED_POSITION = 0.1;
    private static final double BLOCK_OPEN_POSITION = 0.4;
    // Same startup positions as TeleRedV4 and TeleBlueV4.
    private static final double FLOWER_UP_POSITION = 0.63;
    private static final double FLOWER_DOWN_POSITION = 0.52;
    private static final double INTAKE_LEFT_DOWN_POSITION = 0.64;
    private static final double INTAKE_RIGHT_DOWN_POSITION = 0.46;
    // Matches V3: right roller reversed, negative power pulls balls inward.
    private static final double INTAKE_POWER = -1.0;
    // Collection window starts on arrival, including contact near the endpoint.
    private static final double FLOWER_COLLECTION_SECONDS = 2.5;
    private static final int TURRET_ENCODER_PORT = 0;
    private static final double TURRET_TICKS_PER_DEGREE = 8192.0 * (90.0 / 24.0) / 360.0;

    private Follower follower;
    private DcMotor rollLeft, rollRight;
    private DcMotorEx flyFront, flyBack;
    private Servo intakeLeft, intakeRight, blockServo, flowerServo;
    private CRServo leftTurretServo, rightTurretServo;
    private GoBildaPinpointDriver odo;
    private List<LynxModule> hubs;
    private LynxModule turretEncoderHub;
    private int turretZeroTicks;
    private AutoTeleopState lastRobotState;
    private double shotTargetDegrees;
    // Compare against the exact RPMs captured for this shot, even if Panels changes later.
    private double commandedFrontRpm, commandedBackRpm;
    private final ElapsedTime clock = new ElapsedTime();
    private final JackbotsTeleOpv3.SmoothTurretController turretController =
            new JackbotsTeleOpv3.SmoothTurretController();

    private final PoseFactory poseFactory = PoseFactory.degrees();
    // Pedro paths stay in inches. This seeds Pinpoint at the actual robot start,
    // equivalent to (1524 mm, 3352.8 mm, 90 degrees) in Pedro's field axes.
    // The aim/TeleOp frame rotates that heading to 0 degrees.
    private final Pose start = poseFactory.of(60, 132, 270);
    private final Pose leave = poseFactory.of(60, 120, 270);
    private final Pose collectFlower = poseFactory.of(46.8521, 126.5, 90);
    private final Pose collectFlowerControl1 = poseFactory.of(45.1281, 106.4071, 0);
    private final Pose collectFlowerSegment1Start = poseFactory.of(46.8521, 126.5, 270);
    private final Pose collectFlowerSegment1End = poseFactory.of(46.8521, 126.5, 90);
    private final Pose collectFlowerSegment2Heading = poseFactory.of(46.8521, 126.5, 90);
    private final Pose shootPath0 = poseFactory.of(59.7311, 120.3437, 180);
    private final Pose shootPath0Control1 = poseFactory.of(45.214, 106.3172, 0);
    private final Pose shootPath0Segment1Heading = poseFactory.of(59.7311, 120.3437, 90);
    private final Pose shootPath0Segment2Start = poseFactory.of(59.7311, 120.3437, 90);
    private final Pose shootPath0Segment2End = poseFactory.of(59.7311, 120.3437, 180);
    private final Pose park = poseFactory.of(11.3262, 120.3739, 180);

    public Command autoRoutine() {
        return sequential(
                // Flywheels, rollers and intake are started after waitForStart().
                waitMs(7000),
                follow(follower, leave()),
                shoot(),
                instant(() -> {
                    flowerServo.setPosition(FLOWER_DOWN_POSITION);
                    // shoot() stops the rollers after feeding; restart for collection.
                    setIntakePower(INTAKE_POWER);
                }),
                waitMs(500),
                followAndCollect(follower, collectFlower(), FLOWER_COLLECTION_SECONDS),
                follow(follower, shootPath0()),
                instant(() -> flowerServo.setPosition(FLOWER_UP_POSITION)),
                shoot(),
                follow(follower, park())
        );
    }

    /** Same shot sequence as AutoV1: aim, wait for both flywheels, then feed. */
    public Command shoot() {
        ElapsedTime aimTimer = new ElapsedTime();
        ElapsedTime blockerTimer = new ElapsedTime();
        double[] duration = new double[2];
        AutoV1.FlywheelReadiness readiness = new AutoV1.FlywheelReadiness();

        Command aim = Command.build()
                .setStart(() -> {
                    duration[0] = checkedDuration(AIM_TIMEOUT_SECONDS);
                    duration[1] = checkedDuration(BLOCKER_TIME_SECONDS);
                    // Keep the rollers running while aiming and waiting for flywheel readiness.
                    blockServo.setPosition(BLOCK_CLOSED_POSITION);
                    beginAim();
                    // Evaluate at command execution, after arriving at this shooting position.
                    setShotFlywheelSpeeds();
                    aimTimer.reset();
                })
                .setExecute(this::updateAim)
                .setDone(() -> "ALIGNED".equals(turretController.phase)
                        || aimTimer.seconds() >= duration[0])
                .setEnd(condition -> setTurretPower(0.0));

        Command waitForFlywheels = Command.build()
                .setStart(() -> {
                    blockServo.setPosition(BLOCK_CLOSED_POSITION);
                    readiness.reset();
                })
                .setDone(() -> readiness.update(clock.seconds(),
                        flyFront.getVelocity() * 60.0 / flyFront.getMotorType().getTicksPerRev(),
                        flyBack.getVelocity() * 60.0 / flyBack.getMotorType().getTicksPerRev(),
                        commandedFrontRpm, commandedBackRpm,
                        FLY_FRONT_READY_TOLERANCE_RPM, FLY_BACK_READY_TOLERANCE_RPM,
                        FLYWHEEL_READY_HOLD_SECONDS));

        Command feed = Command.build()
                .setStart(() -> {
                    setIntakePower(INTAKE_POWER);
                    blockServo.setPosition(BLOCK_OPEN_POSITION);
                    blockerTimer.reset();
                })
                .setDone(() -> blockerTimer.seconds() >= duration[1])
                .setEnd(condition -> stopFeeding());

        return sequential(aim, waitForFlywheels, feed);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        try {
            configureMechanisms();
            // This also initializes Pinpoint. Keep Pedro's path frame in inches;
            // odometryPose converts live odometry to mm for aiming and TeleOp.
            follower.setPose(start);
            telemetry.setCaptionValueSeparator(": ");

            while (opModeInInit()) {
                clearBulkCaches();
                follower.update();
                reportPosition();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            // Set the servo startup positions only after START.
            flowerServo.setPosition(FLOWER_UP_POSITION);
            intakeLeft.setPosition(INTAKE_LEFT_DOWN_POSITION);
            intakeRight.setPosition(INTAKE_RIGHT_DOWN_POSITION);

            // The turret must be pointed straight ahead before START; capture its zero now.
            clearBulkCaches();
            turretZeroTicks = readTurretTicks();
            captureRobotState();
            setShotFlywheelSpeeds();
            setIntakePower(INTAKE_POWER);
            schedule(autoRoutine());

            while (opModeIsActive()) {
                // The follower refreshes the shared Pinpoint localizer each loop.
                clearBulkCaches();
                follower.update();
                captureRobotState();
                Scheduler.execute();
                reportPosition();
                idle();
            }
        } finally {
            try {
                Scheduler.reset();
            } finally {
                try {
                    stopMechanisms();
                } finally {
                    try {
                        follower.stop();
                    } finally {
                        saveRobotState();
                    }
                }
            }
        }
    }

    public Path leave() {
        return Paths.line(start, leave).constant(leave);
    }

    public Path collectFlower() {
        return Paths.curve(leave, collectFlowerControl1, collectFlower)
                .heading(Interpolator.piecewise()
                        .until(0.4695, Interpolator.linear(collectFlowerSegment1Start, collectFlowerSegment1End))
                        .until(1, Interpolator.constant(collectFlowerSegment2Heading)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootPath0() {
        return Paths.curve(collectFlower, shootPath0Control1, shootPath0)
                .heading(Interpolator.piecewise()
                        .until(0.4985, Interpolator.constant(shootPath0Segment1Heading))
                        .until(1, Interpolator.linear(shootPath0Segment2Start, shootPath0Segment2End)));
    }

    private void captureRobotState() {
        if (isStopRequested() || odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return;
        Pose pose = odometryPose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) return;
        double turretAngle = ((long) readTurretTicks() - turretZeroTicks) / TURRET_TICKS_PER_DEGREE;
        lastRobotState = new AutoTeleopState(pose.x(), pose.y(),
                Math.toDegrees(pose.heading()), turretAngle);
    }

    /** Save at shutdown, including driver STOP; hardware reads may be interrupted by then. */
    public void saveRobotState() {
        if (lastRobotState == null) {
            telemetry.addData("Auto handoff", "Not saved: no valid sample after START");
        } else {
            try {
                telemetry.addData("Auto handoff saved", lastRobotState.save().getAbsolutePath());
            } catch (IOException | SecurityException e) {
                telemetry.addData("Auto handoff save failed", e.getMessage());
            }
        }
        telemetry.update();
    }

    public Path park() {
        return Paths.line(shootPath0, park).constant(park);
    }

    private Pose odometryPose() {
        return AutoGeometry.robotPoseMm(follower.pose());
    }

    private void reportPosition() {
        telemetry.addData("Shot front / back target RPM", "%.0f / %.0f", commandedFrontRpm, commandedBackRpm);
        Pose fieldPose = follower.pose();
        telemetry.addData("Field position", "(%.2fmm, %.2fmm, %.2fdeg)",
                fieldPose.x() * AutoGeometry.MM_PER_INCH, fieldPose.y() * AutoGeometry.MM_PER_INCH,
                Math.toDegrees(fieldPose.heading()));
        Pose pose = odometryPose();
        telemetry.addData("Aim / TeleOp position", "(%.2fmm, %.2fmm, %.2fdeg)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
        telemetry.update();
    }

    private void setShotFlywheelSpeeds() {
        if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            throw new IllegalStateException("Pinpoint is not ready to calculate shooting RPM.");
        }
        Pose pose = odometryPose();
        JackbotsTeleOpv3.FieldGoal goal = JackbotsTeleOpv3.FieldGoal.forRobotX(pose.x());
        double frontRpm = FlywheelSpeed.frontAutoTargetRpm();
        double backRpm = FlywheelSpeed.backTargetRpm(pose.x(), pose.y(), goal.xMm, goal.yMm);
        if (!Double.isFinite(frontRpm) || !Double.isFinite(backRpm) || frontRpm == 0 || backRpm == 0) {
            throw new IllegalStateException("Invalid shooting pose or FlywheelSpeed settings.");
        }
        commandedFrontRpm = frontRpm;
        commandedBackRpm = backRpm;
        flyFront.setVelocity(commandedFrontRpm * flyFront.getMotorType().getTicksPerRev() / 60.0);
        flyBack.setVelocity(commandedBackRpm * flyBack.getMotorType().getTicksPerRev() / 60.0);
    }

    private void beginAim() {
        // Sample the cell bearing only when shoot() starts, after the path finishes.
        if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            throw new IllegalStateException("Pinpoint is not ready to aim.");
        }
        Pose pose = odometryPose();
        shotTargetDegrees = new JackbotsTeleOpv3.TurretTarget(
                pose.x(), pose.y(), pose.heading()).idealTheta;
        if (!Double.isFinite(shotTargetDegrees)) {
            throw new IllegalStateException("Cannot aim at the cell from the current pose.");
        }
        long ticks = (long) readTurretTicks() - turretZeroTicks;
        // Clear controller history for this shot without changing the START zero.
        turretController.rebase(ticks / TURRET_TICKS_PER_DEGREE, ticks, clock.seconds());
    }

    private void updateAim() {
        long ticks = (long) readTurretTicks() - turretZeroTicks;
        double maxPower = JackbotsTeleOpv3.TURRET_MAX_SPEED;
        TurretAimController.Settings settings = new TurretAimController.Settings(
                JackbotsTeleOpv3.TURRET_P, JackbotsTeleOpv3.TURRET_I,
                JackbotsTeleOpv3.TURRET_D, JackbotsTeleOpv3.TURRET_F,
                JackbotsTeleOpv3.TURRET_MIN_SPEED, maxPower, 0.2, maxPower,
                2 * JackbotsTeleOpv3.TURRET_LIMIT_DEGREES, JackbotsTeleOpv3.TURRET_TOLERANCE_DEGREES);
        // Encoder feedback moves toward the captured angle only during the aiming window.
        double power = turretController.update(ticks / TURRET_TICKS_PER_DEGREE, ticks,
                clock.seconds(), false, false, settings, true,
                JackbotsTeleOpv3.OdometryHealth.READY, shotTargetDegrees);
        setTurretPower(power);
        if ("FAULT".equals(turretController.phase)) {
            throw new IllegalStateException(turretController.getState());
        }
    }

    private void configureMechanisms() {
        rollLeft = hardwareMap.get(DcMotor.class, "rollLeft");
        rollRight = hardwareMap.get(DcMotor.class, "rollRight");
        flyFront = hardwareMap.get(DcMotorEx.class, "flyFront");
        flyBack = hardwareMap.get(DcMotorEx.class, "flyBack");
        intakeLeft = hardwareMap.get(Servo.class, "intakeLeft");
        intakeRight = hardwareMap.get(Servo.class, "intakeRight");
        blockServo = hardwareMap.get(Servo.class, "blockServo");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        leftTurretServo = hardwareMap.get(CRServo.class, "leftTurretServo");
        rightTurretServo = hardwareMap.get(CRServo.class, "rightTurretServo");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        stopMechanisms();

        rollLeft.setDirection(DcMotor.Direction.FORWARD);
        rollRight.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor roller : new DcMotor[] {rollLeft, rollRight}) {
            roller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            roller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // Same motor gearing and velocity gains as JackbotsTeleOpv3.
        configureFlywheel(flyFront, 1150.0, 1.0 + 46.0 / 11.0, 50.0);
        configureFlywheel(flyBack, 6000.0, 1.0, 100.0);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            if (!hub.isParent()) {
                if (turretEncoderHub != null) {
                    throw new IllegalStateException("Multiple Expansion Hubs: select turret encoder Hub explicitly.");
                }
                turretEncoderHub = hub;
            }
        }
        if (turretEncoderHub == null) {
            throw new IllegalStateException("Turret encoder Expansion Hub missing; check RS485 connection.");
        }
    }

    private static void configureFlywheel(DcMotorEx motor, double maxRpm, double gearing, double p) {
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorConfigurationType type = motor.getMotorType().clone();
        type.setMaxRPM(maxRpm);
        type.setTicksPerRev(28.0 * gearing);
        type.setGearing(gearing);
        motor.setMotorType(type);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(p, 0.0, 0.0,
                32767.0 / (maxRpm * type.getTicksPerRev() / 60.0));
    }

    private int readTurretTicks() {
        LynxModule.BulkData data = turretEncoderHub.getBulkData();
        if (data.isFake()) throw new IllegalStateException("Turret encoder read failed.");
        return data.getMotorCurrentPosition(TURRET_ENCODER_PORT);
    }

    private void clearBulkCaches() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    private void setTurretPower(double power) {
        if (leftTurretServo != null) leftTurretServo.setPower(power);
        if (rightTurretServo != null) rightTurretServo.setPower(power);
    }

    private void setIntakePower(double power) {
        if (rollLeft != null) rollLeft.setPower(power);
        if (rollRight != null) rollRight.setPower(power);
    }

    private void stopFeeding() {
        if (blockServo != null) blockServo.setPosition(BLOCK_CLOSED_POSITION);
        setIntakePower(0.0);
    }

    private void stopMechanisms() {
        setTurretPower(0.0);
        stopFeeding();
        if (flyFront != null) flyFront.setPower(0.0);
        if (flyBack != null) flyBack.setPower(0.0);
    }

    private static double checkedDuration(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException("Shooting durations must be finite and nonnegative.");
        }
        return seconds;
    }
}
