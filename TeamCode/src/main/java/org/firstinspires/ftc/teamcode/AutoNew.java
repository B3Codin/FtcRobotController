package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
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

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.IOException;
import java.util.List;

@Configurable
@Autonomous(name = "AutoNew", group = "Autonomous")
public class AutoNew extends LinearOpMode {
    // Seconds; adjustable here or in Panels under AutoNew. Read once per shot.
    // Maximum total time to aim and reach flywheel speed before feeding anyway.
    public static volatile double SHOOT_TIMEOUT_SECONDS = 3.0;
    public static volatile double BLOCKER_TIME_SECONDS = 1.0;
    // Fixed shooting targets, captured at START and held for the entire autonomous run.
    public static volatile double FLY_FRONT_TARGET_RPM = -1150;
    public static volatile double FLY_BACK_TARGET_RPM = -1900;
    // Both encoder speeds must stay within these RPM tolerances before opening.
    public static volatile double FLY_FRONT_READY_TOLERANCE_RPM = 75;
    public static volatile double FLY_BACK_READY_TOLERANCE_RPM = 100;
    public static volatile double FLYWHEEL_READY_HOLD_SECONDS = 0.25;

    private static final double BLOCK_CLOSED_POSITION = 0.1;
    private static final double BLOCK_OPEN_POSITION = 0.4;
    // Same startup positions as TeleRedV4 and TeleBlueV4.
    private static final double FLOWER_UP_POSITION = 0.63;
    private static final double INTAKE_LEFT_DOWN_POSITION = 0.64;
    private static final double INTAKE_RIGHT_DOWN_POSITION = 0.46;
    // Matches V3: right roller reversed, negative power pulls balls inward.
    private static final double INTAKE_POWER = -1.0;
    private static final int TURRET_ENCODER_PORT = 0;

    private Follower follower;
    private final AutoTelemetry.PathTimeout positionTimeout = new AutoTelemetry.PathTimeout();
    private AutoV1.ShotReadiness activeShotReadiness;
    private DcMotor rollLeft, rollRight;
    private DcMotorEx flyFront, flyBack;
    private Servo intakeLeft, intakeRight, blockServo, flowerServo;
    private CRServo leftTurretServo, rightTurretServo;
    private GoBildaPinpointDriver odo;
    private List<LynxModule> hubs;
    private LynxModule turretEncoderHub;
    private AutoTeleopState lastRobotState;
    // Readiness uses the exact RPMs commanded at START, even if Panels changes later.
    private double commandedFrontRpm, commandedBackRpm;
    private final ElapsedTime clock = new ElapsedTime();
    private final AutoTurret turret = new AutoTurret(this::readTurretTicks, clock::seconds);

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPos = poseFactory.of(58.8, 7.8, 90);
    private final Pose leave = poseFactory.of(58.8, 20, 90);
    private final Pose park = poseFactory.of(8.9675, 90.4403, 90);
    private final Pose parkControl1 = poseFactory.of(24.6971, 28.7942, 0);

    public Command autoRoutine() {
        return sequential(
                // Flywheels, rollers and intake are started after waitForStart().
                follow(follower, leave()),
                shoot(),
                follow(follower, park())
        );
    }

    /** Same shot sequence as AutoV1: prepare for up to three seconds, then feed. */
    public Command shoot() {
        ElapsedTime blockerTimer = new ElapsedTime();
        double[] blockerDuration = new double[1];
        AutoV1.ShotReadiness readiness = new AutoV1.ShotReadiness();

        Command prepare = Command.build()
                .setStart(() -> {
                    blockerDuration[0] = checkedDuration(BLOCKER_TIME_SECONDS);
                    // Start the shared deadline when this shot executes, not when it is scheduled.
                    readiness.reset(clock.seconds(), checkedDuration(SHOOT_TIMEOUT_SECONDS));
                    activeShotReadiness = readiness;
                    blockServo.setPosition(BLOCK_CLOSED_POSITION);
                    beginAim();
                })
                .setExecute(this::updateAim)
                .setDone(() -> readiness.update(clock.seconds(),
                        turret.aligned(),
                        flyFront.getVelocity() * 60.0 / flyFront.getMotorType().getTicksPerRev(),
                        flyBack.getVelocity() * 60.0 / flyBack.getMotorType().getTicksPerRev(),
                        commandedFrontRpm, commandedBackRpm,
                        FLY_FRONT_READY_TOLERANCE_RPM, FLY_BACK_READY_TOLERANCE_RPM,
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
            // odometryPose converts live odometry to mm for aiming and TeleOp.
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

            // The turret must be pointed straight ahead before START; capture its zero now.
            clearBulkCaches();
            turret.zero();
            captureRobotState();
            startFlywheels();
            setIntakePower(INTAKE_POWER);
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

    public Path park() {
        return Paths.curve(leave, parkControl1, park).constant(park);
    }

    private void captureRobotState() {
        if (isStopRequested() || odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return;
        Pose pose = odometryPose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) return;
        lastRobotState = new AutoTeleopState(pose.x(), pose.y(),
                Math.toDegrees(pose.heading()), turret.sampleForHandoff());
    }

    /** Save at shutdown, including driver STOP; hardware reads may be interrupted by then. */
    public void saveRobotState() {
        if (lastRobotState == null) return;
        try {
            lastRobotState.save();
        } catch (IOException | SecurityException e) {
            RobotLog.ee("AutoNew", "Auto handoff save failed: %s", e.getMessage());
        }
    }

    private Pose odometryPose() {
        return AutoGeometry.robotPoseMm(follower.pose());
    }

    private void reportPosition() {
        positionTimeout.observePath(follower);
        double frontError = commandedFrontRpm
                - flyFront.getVelocity() * 60.0 / flyFront.getMotorType().getTicksPerRev();
        double backError = commandedBackRpm
                - flyBack.getVelocity() * 60.0 / flyBack.getMotorType().getTicksPerRev();
        AutoTelemetry.report(telemetry, odometryPose(), positionTimeout.timedOut(),
                turret, activeShotReadiness != null && activeShotReadiness.turretTimedOut(),
                frontError, backError, activeShotReadiness != null && activeShotReadiness.flywheelTimedOut());
    }

    private void startFlywheels() {
        double frontRpm = FLY_FRONT_TARGET_RPM;
        double backRpm = FLY_BACK_TARGET_RPM;
        if (!Double.isFinite(frontRpm) || frontRpm >= 0 || frontRpm < -1150
                || !Double.isFinite(backRpm) || backRpm >= 0 || backRpm < -6000) {
            throw new IllegalStateException("Invalid fixed flywheel RPM targets.");
        }
        commandedFrontRpm = frontRpm;
        commandedBackRpm = backRpm;
        flyFront.setVelocity(commandedFrontRpm * flyFront.getMotorType().getTicksPerRev() / 60.0);
        flyBack.setVelocity(commandedBackRpm * flyBack.getMotorType().getTicksPerRev() / 60.0);
    }

    private void beginAim() {
        Pose pose = odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY ? odometryPose() : null;
        if (!turret.beginAim(pose)) setTurretPower(0.0);
    }

    private void updateAim() {
        setTurretPower(turret.updateAim());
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
        configureFlywheel(flyFront, 1150.0, 1.0 + 46.0 / 11.0, 60.0);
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

    private static double checkedDuration(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException("Shooting durations must be finite and nonnegative.");
        }
        return seconds;
    }
}
