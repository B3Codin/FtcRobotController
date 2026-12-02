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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Configurable
@Autonomous(name = "AutoV1", group = "Autonomous")
public class AutoV1 extends LinearOpMode {
    // Seconds; adjustable here or in Panels under AutoV1. Read once per shot.
    public static volatile double AIM_TIME_SECONDS = 0.5;
    public static volatile double BLOCKER_TIME_SECONDS = 0.5;
    public static volatile double FLY_FRONT_TARGET_RPM = -965;
    public static volatile double FLY_BACK_TARGET_RPM = -1875;

    private static final double MM_PER_INCH = 25.4;
    private static final double BLOCK_CLOSED_POSITION = 0.1;
    private static final double BLOCK_OPEN_POSITION = 0.4;
    // Matches V3: right roller reversed, negative power pulls balls inward.
    private static final double INTAKE_POWER = -1.0;
    private static final int TURRET_ENCODER_PORT = 0;
    private static final double TURRET_TICKS_PER_DEGREE = 8192.0 * (90.0 / 24.0) / 360.0;

    private Follower follower;
    private DcMotor rollLeft, rollRight;
    private DcMotorEx flyFront, flyBack;
    private Servo blockServo;
    private CRServo leftTurretServo, rightTurretServo;
    private GoBildaPinpointDriver odo;
    private List<LynxModule> hubs;
    private LynxModule turretEncoderHub;
    private int turretZeroTicks;
    private double shotTargetDegrees;
    private final ElapsedTime clock = new ElapsedTime();
    private final JackbotsTeleOpv3.SmoothTurretController turretController =
            new JackbotsTeleOpv3.SmoothTurretController();

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPos = poseFactory.of(58.8, 7.8, 90);
    private final Pose leave = poseFactory.of(58.8, 20, 90);

    // Same field origin, with +X forward/up-field and +Y left.
    // Pedro +Y becomes +X; Pedro +X becomes -Y.
    private final double startXmm = startPos.y() * MM_PER_INCH;  // 198.12 mm
    private final double startYmm = -startPos.x() * MM_PER_INCH; // -1493.52 mm

    public Command autoRoutine() {
        return sequential(follow(follower, leave()), shoot());
    }

    /** Aim once, then feed for a timed blocker opening. No blocking sleeps. */
    public Command shoot() {
        ElapsedTime aimTimer = new ElapsedTime();
        ElapsedTime blockerTimer = new ElapsedTime();
        double[] duration = new double[2];

        Command aim = Command.build()
                .setStart(() -> {
                    duration[0] = checkedDuration(AIM_TIME_SECONDS);
                    duration[1] = checkedDuration(BLOCKER_TIME_SECONDS);
                    stopFeeding();
                    beginAim();
                    aimTimer.reset();
                })
                .setExecute(this::updateAim)
                .setDone(() -> aimTimer.seconds() >= duration[0])
                .setEnd(condition -> setTurretPower(0.0));

        Command feed = Command.build()
                .setStart(() -> {
                    setIntakePower(INTAKE_POWER);
                    blockServo.setPosition(BLOCK_OPEN_POSITION);
                    blockerTimer.reset();
                })
                .setDone(() -> blockerTimer.seconds() >= duration[1])
                .setEnd(condition -> stopFeeding());

        return sequential(aim, feed);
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
                follower.update();
                reportPosition();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            // Point the turret straight ahead before START, as in JackbotsTeleOpv3.
            clearBulkCaches();
            turretZeroTicks = readTurretTicks();
            flyFront.setVelocity(FLY_FRONT_TARGET_RPM * flyFront.getMotorType().getTicksPerRev() / 60.0);
            flyBack.setVelocity(FLY_BACK_TARGET_RPM * flyBack.getMotorType().getTicksPerRev() / 60.0);
            schedule(autoRoutine());

            while (opModeIsActive()) {
                // The follower refreshes the shared Pinpoint localizer each loop.
                clearBulkCaches();
                follower.update();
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
                    follower.stop();
                }
            }
        }
    }

    public Path leave() {
        return Paths.line(startPos, leave).linear(startPos, leave);
    }

    private Pose odometryPose() {
        Pose pose = follower.pose();
        double xMm = startXmm + (pose.y() - startPos.y()) * MM_PER_INCH;
        double yMm = startYmm - (pose.x() - startPos.x()) * MM_PER_INCH;
        // Rotate heading with the axes: Pedro 90 degrees is forward (0 degrees).
        return new Pose(xMm, yMm, AngleUnit.normalizeRadians(pose.heading() - Math.PI / 2.0));
    }

    private void reportPosition() {
        Pose pose = odometryPose();
        telemetry.addData("Position", "(%.2fmm, %.2fmm, %.2fdeg)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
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
        blockServo = hardwareMap.get(Servo.class, "blockServo");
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
