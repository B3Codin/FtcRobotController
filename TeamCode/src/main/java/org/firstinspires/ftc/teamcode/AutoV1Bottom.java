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
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;
import java.util.List;

@Configurable
@Autonomous(name = "AutoV1Bottom", group = "Autonomous")
public class AutoV1Bottom extends LinearOpMode {
    // Seconds; adjustable here or in Panels under AutoV1Bottom. Read once per shot.
    // Maximum total time to aim and reach flywheel speed before feeding anyway.
    public static volatile double FIRST_SHOOT_TIMEOUT_SECONDS = 3.5;
    public static volatile double SHOOT_TIMEOUT_SECONDS = 2.0;
    public static volatile double BLOCKER_TIME_SECONDS = 1.5;
    // Back-wheel RPM target, captured at START and held for the entire autonomous run.
    public static volatile double FLY_BACK_TARGET_RPM = -1800;
    // Back-wheel speed must stay within its RPM tolerance before opening.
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
    // Collection windows start on arrival, including contact near the endpoint.
    private static final double GARDEN_COLLECTION_SECONDS = 1.0;
    private static final double FLOWER_COLLECTION_SECONDS = 2.5;
    private static final int TURRET_ENCODER_PORT = 0;
    private static final double TURRET_TICKS_PER_DEGREE = 8192.0 * (90.0 / 24.0) / 360.0;

    private Follower follower;
    private final AutoTelemetry.PathTimeout positionTimeout = new AutoTelemetry.PathTimeout();
    private AutoV1Bottom.ShotReadiness activeShotReadiness;
    private DcMotor rollLeft, rollRight;
    private DcMotorEx flyFront, flyBack;
    private Servo intakeLeft, intakeRight, blockServo, flowerServo;
    private CRServo leftTurretServo, rightTurretServo;
    private GoBildaPinpointDriver odo;
    private List<LynxModule> hubs;
    private LynxModule turretEncoderHub;
    private int turretZeroTicks;
    private AutoTeleopState lastRobotState;
    private double shotTargetDegrees = Double.NaN;
    // Readiness uses the back RPM commanded at START, even if Panels changes later.
    private double commandedBackRpm;
    private final ElapsedTime clock = new ElapsedTime();
    private final JackbotsTeleOpv3.SmoothTurretController turretController =
            new JackbotsTeleOpv3.SmoothTurretController();

    // Shared with flywheelTest so both initialize odometry at the same field position.
    static final Pose START_POSE = PoseFactory.degrees().of(55.5, 9.5, 90);
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPos = START_POSE;
    private final Pose leave = poseFactory.of(55.5, 20, 90);
    private final Pose collectGarden = poseFactory.of(13.28, 9.0826, 180);
    private final Pose collectGardenControl1 = poseFactory.of(52.1325, 17.6557, 0);
    private final Pose collectGardenControl2 = poseFactory.of(18.1496, 5.0456, 0);
    private final Pose collectGardenSegment1Start = poseFactory.of(13.28, 9.0826, 90);
    private final Pose collectGardenSegment1End = poseFactory.of(13.28, 9.0826, 180);
    private final Pose collectGardenSegment2Start = poseFactory.of(13.28, 9.0826, 180);
    private final Pose collectGardenSegment2End = poseFactory.of(13.28, 9.0826, 180);
    private final Pose shootPath = poseFactory.of(57.78, 122.8664, -90);
    private final Pose shootPathControl1 = poseFactory.of(86.1951, 23.0886, 0);
    private final Pose shootPathControl2 = poseFactory.of(53.593, 43.6044, 0);
    private final Pose shootPathControl3 = poseFactory.of(60.4291, 79.6768, 0);
    private final Pose shootPathControl4 = poseFactory.of(61.4384, 116.4352, 0);
    private final Pose shootPathSegment1Start = poseFactory.of(57.78, 122.8664, 180);
    private final Pose shootPathSegment1End = poseFactory.of(57.78, 122.8664, 270);
    private final Pose shootPathSegment2Heading = poseFactory.of(57.78, 122.8664, 270);
    private final Pose collectFlower = poseFactory.of(46.9719, 130.18, 90);
    private final Pose collectFlowerControl1 = poseFactory.of(45.835, 98.9878, 0);
    private final Pose collectFlowerSegment1Start = poseFactory.of(46.9719, 130.18, 270);
    private final Pose collectFlowerSegment1End = poseFactory.of(46.9719, 130.18, 90);
    private final Pose collectFlowerSegment2Start = poseFactory.of(46.9719, 130.18, 90);
    private final Pose collectFlowerSegment2End = poseFactory.of(46.9719, 130.18, 90);
    private final Pose shootPath0 = poseFactory.of(57.5468, 122.9356, 270);
    private final Pose shootPath0Control1 = poseFactory.of(50.2695, 113.4867, 0);
    private final Pose shootPath0Segment1Heading = poseFactory.of(57.5468, 122.9356, 90);
    private final Pose shootPath0Segment2Start = poseFactory.of(57.5468, 122.9356, 90);
    private final Pose shootPath0Segment2End = poseFactory.of(57.5468, 122.9356, 270);
    private final Pose park = poseFactory.of(13.3719, 92.3604, 270);
    private final Pose parkControl1 = poseFactory.of(35.0642, 90.5394, 0);
    public Command autoRoutine() {
        return sequential(
                follow(follower, leave()),
                shoot(true),
                instant(() -> setIntakePower(INTAKE_POWER)),
                followAndCollect(follower, collectGarden(), GARDEN_COLLECTION_SECONDS),
                follow(follower, shootPath()),
                shoot(),
                instant(() -> {
                    flowerServo.setPosition(FLOWER_DOWN_POSITION);
                    setIntakePower(INTAKE_POWER);
                }),
                followAndCollect(follower, collectFlower(), FLOWER_COLLECTION_SECONDS),
                follow(follower, shootPath0()),
                instant(() -> flowerServo.setPosition(FLOWER_UP_POSITION)),
                shoot(),
                instant(() -> flowerServo.setPosition(FLOWER_DOWN_POSITION)),
                waitMs(500),
                follow(follower, park())
        );
    }

    /** Aim and rev for up to three seconds, then feed for a timed blocker opening. */
    public Command shoot() {
        return shoot(false);
    }

    /** The opening shot gets extra spin-up time; later shots use the normal deadline. */
    private Command shoot(boolean firstShot) {
        ElapsedTime blockerTimer = new ElapsedTime();
        double[] blockerDuration = new double[1];
        ShotReadiness readiness = new ShotReadiness();

        Command prepare = Command.build()
                .setStart(() -> {
                    blockerDuration[0] = checkedDuration(BLOCKER_TIME_SECONDS);
                    // Start the shared deadline when this shot executes, not when it is scheduled.
                    readiness.reset(clock.seconds(), checkedDuration(
                            firstShot ? FIRST_SHOOT_TIMEOUT_SECONDS : SHOOT_TIMEOUT_SECONDS));
                    activeShotReadiness = readiness;
                    stopFeeding(); // Rollers stay off while aiming and waiting for flywheel speed.
                    beginAim();
                })
                .setExecute(this::updateAim)
                .setDone(() -> readiness.update(clock.seconds(),
                        Double.isFinite(shotTargetDegrees) && "ALIGNED".equals(turretController.phase),
                        flyBack.getVelocity() * 60.0 / flyBack.getMotorType().getTicksPerRev(),
                        commandedBackRpm, FLY_BACK_READY_TOLERANCE_RPM,
                        FLYWHEEL_READY_HOLD_SECONDS))
                .setEnd(condition -> setTurretPower(0.0));

        Command feed = Command.build()
                .setStart(() -> {
                    setIntakePower(INTAKE_POWER);
                    blockServo.setPosition(BLOCK_OPEN_POSITION);
                    blockerTimer.reset();
                })
                .setDone(() -> blockerTimer.seconds() >= blockerDuration[0])
                .setEnd(condition -> stopFeeding());

        return sequential(prepare, feed);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        try {
            configureMechanisms();
            // This also initializes Pinpoint. Keep Pedro's path frame in inches;
            // reportPosition converts its live odometry into the requested frame.
            follower.setPose(startPos);
            telemetry.setCaptionValueSeparator(": ");

            while (opModeInInit()) {
                clearBulkCaches();
                positionTimeout.updateFollower(follower);
                reportPosition();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            // Set the servo startup positions only after START.
            flowerServo.setPosition(FLOWER_UP_POSITION);
            intakeLeft.setPosition(INTAKE_LEFT_DOWN_POSITION);
            intakeRight.setPosition(INTAKE_RIGHT_DOWN_POSITION);

            // Point the turret straight ahead before START, as in JackbotsTeleOpv3.
            clearBulkCaches();
            turretZeroTicks = readTurretTicks();
            captureRobotState();
            startFlywheels();
            schedule(autoRoutine());

            while (opModeIsActive()) {
                // The follower refreshes the shared Pinpoint localizer each loop.
                clearBulkCaches();
                positionTimeout.updateFollower(follower);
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
        return Paths.line(startPos, leave).linear(startPos, leave);
    }

    public Path collectGarden() {
        return Paths.curve(leave, collectGardenControl1, collectGardenControl2, collectGarden)
                .heading(Interpolator.piecewise()
                        .until(0.7009, Interpolator.linear(collectGardenSegment1Start, collectGardenSegment1End))
                        .until(1, Interpolator.linear(collectGardenSegment2Start, collectGardenSegment2End)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    // Separate name from shoot(), which operates the turret, flywheels and blocker.
    public Path shootPath() {
        return Paths.curve(collectGarden, shootPathControl1, shootPathControl2, shootPathControl3, shootPathControl4, shootPath)
                .heading(Interpolator.piecewise()
                        .until(0.2197, Interpolator.linear(shootPathSegment1Start, shootPathSegment1End))
                        .until(1, Interpolator.constant(shootPathSegment2Heading)));
    }

    public Path collectFlower() {
        return Paths.curve(shootPath, collectFlowerControl1, collectFlower)
                .heading(Interpolator.piecewise()
                        .until(0.7707, Interpolator.linear(collectFlowerSegment1Start, collectFlowerSegment1End))
                        .until(1, Interpolator.linear(collectFlowerSegment2Start, collectFlowerSegment2End)));
    }

    public Path shootPath0() {
        return Paths.curve(collectFlower, shootPath0Control1, shootPath0)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(shootPath0Segment1Heading))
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
        if (lastRobotState == null) return;
        try {
            lastRobotState.save();
        } catch (IOException | SecurityException e) {
            RobotLog.ee("AutoV1", "Auto handoff save failed: %s", e.getMessage());
        }
    }

    public Path park() {
        return Paths.curve(shootPath0, parkControl1, park).constant(park);
    }

    private Pose odometryPose() {
        return AutoGeometry.robotPoseMm(follower.pose());
    }

    private void reportPosition() {
        positionTimeout.observePath(follower);
        double turretError = lastRobotState == null ? Double.NaN
                : AngleUnit.normalizeDegrees(shotTargetDegrees - lastRobotState.turretAngleDegrees);
        double backRpm = flyBack.getVelocity() * 60.0 / flyBack.getMotorType().getTicksPerRev();
        AutoV1Bottom.reportShootingTelemetry(telemetry, odometryPose(), positionTimeout.timedOut(),
                turretError, activeShotReadiness != null && activeShotReadiness.turretTimedOut(),
                flyFront.getPower(), backRpm, commandedBackRpm,
                activeShotReadiness != null && activeShotReadiness.flywheelTimedOut());
    }

    /** One telemetry frame includes measured speed, commanded speed, and readiness errors. */
    static void reportShootingTelemetry(Telemetry telemetry, Pose poseMm, boolean positionTimedOut,
                                        double turretErrorDegrees, boolean turretTimedOut,
                                        double frontPower, double backRpm, double backTargetRpm,
                                        boolean flywheelTimedOut) {
        telemetry.clearAll();
        AutoTelemetry.position(telemetry, poseMm, positionTimedOut);
        telemetry.addLine("");
        telemetry.addLine("----------TURRET-----------");
        telemetry.addData("Error (deg)", Double.isFinite(turretErrorDegrees)
                ? String.format(java.util.Locale.US, "%.2f", turretErrorDegrees) : "N/A");
        telemetry.addData("Timeout", turretTimedOut);
        telemetry.addLine("");
        telemetry.addLine("----------FLYWHEEL----------");
        telemetry.addData("Front power", "%.1f", frontPower);
        telemetry.addData("BackRPM", "%.0f", backRpm);
        telemetry.addData("Back target (RPM)", "%.0f", backTargetRpm);
        telemetry.addData("Back error (RPM)", "%.2f", backTargetRpm - backRpm);
        telemetry.addData("Timeout", flywheelTimedOut);
        telemetry.update();
    }

    private void startFlywheels() {
        double backRpm = FLY_BACK_TARGET_RPM;
        if (!Double.isFinite(backRpm) || backRpm >= 0 || backRpm < -6000) {
            throw new IllegalStateException("Invalid fixed back flywheel RPM target.");
        }
        commandedBackRpm = backRpm;
        FrontFlywheel.setEnabled(flyFront, true);
        flyBack.setVelocity(commandedBackRpm * flyBack.getMotorType().getTicksPerRev() / 60.0);
    }

    private void beginAim() {
        // Sample the cell bearing only when shoot() starts, after the path finishes.
        shotTargetDegrees = Double.NaN;
        if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            setTurretPower(0.0);
            return; // The shared shot deadline still permits feeding.
        }
        Pose pose = odometryPose();
        shotTargetDegrees = new JackbotsTeleOpv3.TurretTarget(
                pose.x(), pose.y(), pose.heading()).idealTheta;
        if (!Double.isFinite(shotTargetDegrees)) {
            setTurretPower(0.0);
            return;
        }
        long ticks = (long) readTurretTicks() - turretZeroTicks;
        // Clear controller history for this shot without changing the START zero.
        turretController.rebase(ticks / TURRET_TICKS_PER_DEGREE, ticks, clock.seconds());
    }

    private void updateAim() {
        // An unavailable target or controller fault stops turret motion while the deadline runs.
        if (!Double.isFinite(shotTargetDegrees) || "FAULT".equals(turretController.phase)) {
            setTurretPower(0.0);
            return;
        }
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
        setTurretPower("FAULT".equals(turretController.phase) ? 0.0 : power);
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
        // Front uses full power; back uses the same velocity gains as JackbotsTeleOpv3.
        AutoV1Bottom.FrontFlywheel.configure(flyFront);
        configureFlywheel(flyBack, 6000.0, 1.0, 20.0);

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
        motor.setVelocityPIDFCoefficients(p, 0.0, 0.0, 12.0);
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

    /** One deadline covers turret aiming and flywheel spin-up, reset for each executed shot. */
    static final class ShotReadiness {
        private final FlywheelReadiness flywheels = new FlywheelReadiness();
        private double startedAt = Double.NaN;
        private double timeoutSeconds;
        private boolean finished, turretTimedOut, flywheelTimedOut;

        void reset(double now, double timeout) {
            if (!Double.isFinite(now)) throw new IllegalArgumentException("Invalid shot start time.");
            timeoutSeconds = checkedDuration(timeout);
            startedAt = now;
            finished = turretTimedOut = flywheelTimedOut = false;
            flywheels.reset();
        }

        // Keep the two-wheel RPM contract for AutoNew.
        boolean update(double now, boolean turretAligned, double frontRpm, double backRpm,
                       double frontTargetRpm, double backTargetRpm,
                       double frontToleranceRpm, double backToleranceRpm, double holdSeconds) {
            if (finished) return true;
            if (!Double.isFinite(now) || !Double.isFinite(startedAt)) return false;
            boolean atSpeed = flywheels.update(now, frontRpm, backRpm, frontTargetRpm, backTargetRpm,
                    frontToleranceRpm, backToleranceRpm, holdSeconds);
            return finish(now, turretAligned, atSpeed);
        }

        boolean update(double now, boolean turretAligned, double backRpm,
                       double backTargetRpm, double backToleranceRpm, double holdSeconds) {
            if (finished) return true;
            if (!Double.isFinite(now) || !Double.isFinite(startedAt)) return false;
            boolean atSpeed = flywheels.update(now, backRpm, backTargetRpm, backToleranceRpm, holdSeconds);
            return finish(now, turretAligned, atSpeed);
        }

        private boolean finish(double now, boolean turretAligned, boolean atSpeed) {
            if (now - startedAt >= timeoutSeconds) {
                turretTimedOut = !turretAligned;
                flywheelTimedOut = !atSpeed;
                finished = true;
            } else {
                finished = turretAligned && atSpeed;
            }
            return finished;
        }

        boolean turretTimedOut() { return turretTimedOut; }
        boolean flywheelTimedOut() { return flywheelTimedOut; }
    }

    /** Require sustained back-wheel encoder readiness; front runs at fixed power. */
    static final class FlywheelReadiness {
        private double readySince = Double.NaN;

        void reset() {
            readySince = Double.NaN;
        }

        // Legacy RPM-controlled front wheel used by AutoNew.
        boolean update(double now, double frontRpm, double backRpm,
                       double frontTargetRpm, double backTargetRpm,
                       double frontToleranceRpm, double backToleranceRpm, double holdSeconds) {
            if (!atTarget(frontRpm, frontTargetRpm, frontToleranceRpm)) {
                reset();
                return false;
            }
            return update(now, backRpm, backTargetRpm, backToleranceRpm, holdSeconds);
        }

        boolean update(double now, double backRpm, double backTargetRpm,
                       double backToleranceRpm, double holdSeconds) {
            if (!Double.isFinite(now) || !Double.isFinite(holdSeconds) || holdSeconds < 0.0
                    || !atTarget(backRpm, backTargetRpm, backToleranceRpm)) {
                reset();
                return false;
            }
            if (Double.isNaN(readySince) || now < readySince) readySince = now;
            return now - readySince >= holdSeconds;
        }

        private static boolean atTarget(double rpm, double targetRpm, double toleranceRpm) {
            return Double.isFinite(rpm) && Double.isFinite(targetRpm) && targetRpm != 0.0
                    && Double.isFinite(toleranceRpm) && toleranceRpm >= 0.0
                    && Math.signum(rpm) == Math.signum(targetRpm)
                    && Math.abs(rpm - targetRpm) <= toleranceRpm;
        }
    }

    private static double checkedDuration(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException("Shooting durations must be finite and nonnegative.");
        }
        return seconds;
    }

    /** Full-power front flywheel shared by AutoV1-V5 and the V5 alliance teleops. */
    static final class FrontFlywheel {
        private FrontFlywheel() { }

        static void configure(DcMotorEx motor) {
            motor.setPower(0.0);
            // Positive power preserves the firing direction of the former negative RPM command.
            motor.setDirection(DcMotor.Direction.REVERSE);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            // Encoder scaling remains available for measured-RPM telemetry only.
            MotorConfigurationType type = motor.getMotorType().clone();
            double gearing = 1.0 + 46.0 / 11.0;
            type.setMaxRPM(1150.0);
            type.setTicksPerRev(28.0 * gearing);
            type.setGearing(gearing);
            motor.setMotorType(type);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        static void setEnabled(DcMotorEx motor, boolean enabled) {
            motor.setPower(enabled ? 1.0 : 0.0);
        }
    }
}
