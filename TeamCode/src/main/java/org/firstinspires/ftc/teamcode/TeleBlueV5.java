package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.List;

/** Field-relative drive with intake, encoder-controlled goal aiming, and flywheels. */
@Configurable
@TeleOp(name = "TeleBlueV5")
public class TeleBlueV5 extends LinearOpMode {
    // Live in Panels under TeleBlueV5; negative RPM preserves firing direction.
    public static volatile double FLY_FRONT_TARGET_RPM = -965;
    public static volatile double FLY_BACK_TARGET_RPM = -1875;

    // Same Expansion Hub port and gearing as TurretAimTest. Do not reset the
    // shared motor channel: read it directly and restore/capture a software reference at START.
    private static final int TURRET_ENCODER_PORT = 0;
    static final double TURRET_LIMIT_DEGREES = 190.0;

    // Live in Panels under TeleBlueV5. Error is degrees, time is seconds.
    // F is friction feedforward in the direction of error; speeds are servo power (0..1).
    public static volatile double TURRET_P = SmoothTurretController.DEFAULT_P;
    public static volatile double TURRET_I = 0.0;
    public static volatile double TURRET_D = SmoothTurretController.DEFAULT_D;
    public static volatile double TURRET_F = 0.08;
    // Breakaway power is a brief pulse, not a permanent floor during approach/braking.
    static final double DEFAULT_TURRET_MIN_SPEED = 0.0;
    public static volatile double TURRET_MIN_SPEED = DEFAULT_TURRET_MIN_SPEED;
    public static volatile double TURRET_MAX_SPEED = SmoothTurretController.DEFAULT_MAX_POWER;
    // Automatic aiming stops within +/- this many degrees of IdealTheta.
    public static volatile double TURRET_TOLERANCE_DEGREES = 2.0;
    static final double TURRET_STARTUP_GOAL_POWER = 0.3;
    // Live in Panels; set this to the measured angle at rightward magnet entry.
    public static volatile double TURRET_MAGNET_ANGLE_DEGREES = -11.742;
    static final double TURRET_HOMING_POWER = 0.2;
    private static final TurretAimController.Settings HOMING_SETTINGS =
            new TurretAimController.Settings(0, 0, 0, 0, 0, TURRET_HOMING_POWER,
                    TURRET_HOMING_POWER, TURRET_HOMING_POWER, 2 * TURRET_LIMIT_DEGREES, 2);

    private static TurretAimController.Settings turretSettings() {
        // PIDF covers the entire +/-190 degree travel range (up to 380 degrees of error).
        double maxSpeed = TURRET_MAX_SPEED;
        return new TurretAimController.Settings(TURRET_P, TURRET_I, TURRET_D, TURRET_F,
                TURRET_MIN_SPEED, maxSpeed, 0.2, maxSpeed, 2 * TURRET_LIMIT_DEGREES, TURRET_TOLERANCE_DEGREES);
    }

    // Arena origin is the inside bottom-left corner: +X initially forward/up, +Y left.
    static final double START_X_MM = 198.0;
    static final double START_Y_MM = -217.4;
    // Pivot is 48 mm behind the odometry reference, with no lateral offset.
    private static final double TURRET_OFFSET_X_MM = 48.0;
    // Same midfield boundary as the original JackbotsTeleOp, in arena coordinates.
    private static final double GOAL_SWITCH_X_MM = 1829.0;

    // TODO: replace all four placeholders with measured up/down positions.
    private static final double INTAKE_LEFT_UP_POSITION = 0.73;
    private static final double INTAKE_RIGHT_UP_POSITION = 0.00;
    private static final double INTAKE_LEFT_DOWN_POSITION = 0.64;
    private static final double INTAKE_RIGHT_DOWN_POSITION = 0.46;
    private static final double BLOCK_CLOSED_POSITION = 0.1;
    private static final double BLOCK_OPEN_POSITION = 0.4;
    private static final double FLOWER_UP_POSITION = 0.63;
    private static final double FLOWER_DOWN_POSITION = 0.52;

    // Front: geared 1150 RPM goBILDA Yellow Jacket (nominally 5.2:1). Back: direct-drive 6000 RPM.
    private static final double FLY_FRONT_MOTOR_GEARING = 1.0 + 46.0 / 11.0;
    private static final double FLY_FRONT_MOTOR_MAX_RPM = 1150.0;
    private static final double FLY_BACK_MOTOR_GEARING = 1.0;
    private static final double FLY_BACK_MOTOR_MAX_RPM = 6000.0;
    private static final double FLYWHEEL_TICKS_PER_MOTOR_REV = 28.0;
    // REV Hub velocity gains. Start F from each motor's rated speed, with I and D at zero.
    private static final double FLY_FRONT_P = 50;
    private static final double FLY_BACK_P = 100;
    // Flywheel revolutions per gearbox output revolution.
    private static final double FLYWHEEL_RATIO = 1.0;
    private static final double SHOOTER_SAMPLE_INTERVAL_S = 0.10;
    private static final double SHOOTER_READY_HOLD_S = 0.25;
    private static final double FRONT_READY_TOLERANCE_RPM = 75;
    private static final double BACK_READY_TOLERANCE_RPM = 100;
    // Matches the tested direction in RollerTest; the right motor is reversed.
    private static final double INTAKE_ROLLER_POWER = -1.0;
    private static final double OUTTAKE_ROLLER_POWER = 0.5;
    static final BallColor OPPONENT_COLOR = BallColor.RED;
    // ColorSenseTest calibration, applied to every hue.
    private static final float COLOR_GAIN = 2.0f;
    private static final float MIN_COLOR_SIGNAL = 0.005f;
    private static final float MIN_COLOR_SATURATION = 0.20f;
    // RGBTest's 500–2500 us PWM range: violet/purple at 1900 us, green at 1500 us.
    private static final double RGB_OFF = 0.0;
    private static final double RGB_PURPLE = 0.7;
    private static final double RGB_GREEN = 0.5;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor rollLeft, rollRight;
    private DcMotorEx flyFront, flyBack;
    private Servo intakeLeft, intakeRight, blockServo, flowerServo;
    private CRServo leftTurretServo, rightTurretServo;
    private DigitalChannel turretMagnet;
    private boolean sampledMagnetDetected;
    private GoBildaPinpointDriver odo;
    private List<LynxModule> hubs;
    private LynxModule turretEncoderHub, batteryVoltageHub;
    private final ElapsedTime pinpointStartupClock = new ElapsedTime();
    private final StartingPose startingPose = new StartingPose();
    private AutoTeleopState savedAutoState;
    private String handoffStatus = "No saved state; using default pose and straight-ahead turret zero";
    private final TurretTracking turret = new TurretTracking();
    private final ElapsedTime diagnosticClock = new ElapsedTime();
    private CsvLog diagnosticLog;
    private Pose2D diagnosticPose;
    private String diagnosticPhase = "INIT";
    private String diagnosticOdometryStatus = "NOT_SAMPLED";
    private int sampledTurretTicks;
    private boolean diagnosticEncoderValid;
    private double diagnosticTarget = Double.NaN;
    private FieldGoal diagnosticGoal = FieldGoal.forRobotX(START_X_MM);
    private double diagnosticPower;
    private boolean diagnosticFlywheelsEnabled, diagnosticBlockerOpen;
    private double diagnosticRollerPower;
    private double diagnosticShooterSampleAt = Double.NaN;
    private double diagnosticBatteryVoltage = Double.NaN;
    private double diagnosticFrontRpm = Double.NaN, diagnosticBackRpm = Double.NaN;
    private double diagnosticFrontTargetRpm, diagnosticBackTargetRpm;
    private double flywheelsInBandSince = Double.NaN;
    private boolean diagnosticFlywheelsReady;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.frontLeftName.get());
        frontRight = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.frontRightName.get());
        backLeft = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.backLeftName.get());
        backRight = hardwareMap.get(DcMotor.class, Constants.drivetrainConfig.backRightName.get());
        rollLeft = hardwareMap.get(DcMotor.class, "rollLeft");
        rollRight = hardwareMap.get(DcMotor.class, "rollRight");
        flyFront = hardwareMap.get(DcMotorEx.class, "flyFront");
        flyBack = hardwareMap.get(DcMotorEx.class, "flyBack");
        intakeLeft = hardwareMap.get(Servo.class, "intakeLeft");
        intakeRight = hardwareMap.get(Servo.class, "intakeRight");
        blockServo = hardwareMap.get(Servo.class, "blockServo");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        RevColorSensorV3 colorSensor = hardwareMap.get(RevColorSensorV3.class, "colorSensor");
        ServoImplEx[] indicators = {
                hardwareMap.get(ServoImplEx.class, "LeftRGB"),
                hardwareMap.get(ServoImplEx.class, "RightRGB")
        };
        // Keep the configuration names (including spelling) from CRServosTest.
        leftTurretServo = hardwareMap.get(CRServo.class, "leftTurretServo");
        rightTurretServo = hardwareMap.get(CRServo.class, "rightTurretServo");
        odo = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());

        DcMotor[] allMotors = {
                frontLeft, frontRight, backLeft, backRight,
                rollLeft, rollRight, flyFront, flyBack
        };

        try {
            diagnosticClock.reset();
            diagnosticLog = new CsvLog(new File(AppUtil.ROBOT_DATA_DIR, "turret-tracking-blue-v5"));
            writeDiagnostics("OPEN", true);
            blockServo.setPosition(BLOCK_CLOSED_POSITION);
            flowerServo.setPosition(FLOWER_UP_POSITION);
            colorSensor.setGain(COLOR_GAIN);
            for (ServoImplEx indicator : indicators) {
                indicator.setDirection(Servo.Direction.FORWARD);
                indicator.setPwmRange(new PwmControl.PwmRange(500, 2500));
                indicator.setPosition(RGB_PURPLE);
            }
            leftTurretServo.setPower(0.0);
            rightTurretServo.setPower(0.0);
            turretMagnet = hardwareMap.get(DigitalChannel.class, "limitSwitch");
            turretMagnet.setMode(DigitalChannel.Mode.INPUT);
            // Share the hardware configuration used by Pedro Auto Tune and autonomous.
            configurePowerMotor(frontLeft, Constants.drivetrainConfig.frontLeftDirection.get());
            configurePowerMotor(backLeft, Constants.drivetrainConfig.backLeftDirection.get());
            configurePowerMotor(frontRight, Constants.drivetrainConfig.frontRightDirection.get());
            configurePowerMotor(backRight, Constants.drivetrainConfig.backRightDirection.get());
            configurePowerMotor(rollLeft, DcMotor.Direction.FORWARD);
            configurePowerMotor(rollRight, DcMotor.Direction.REVERSE);
            configureFlywheel(flyFront, FLY_FRONT_MOTOR_MAX_RPM, FLY_FRONT_MOTOR_GEARING, FLY_FRONT_P);
            configureFlywheel(flyBack, FLY_BACK_MOTOR_MAX_RPM, FLY_BACK_MOTOR_GEARING, FLY_BACK_P);
            double frontTicksPerSecondPerRPM = flyFront.getMotorType().getTicksPerRev() / (60.0 * FLYWHEEL_RATIO);
            double backTicksPerSecondPerRPM = flyBack.getMotorType().getTicksPerRev() / (60.0 * FLYWHEEL_RATIO);
            loadAutoState();
            configurePinpoint();
            configureTurretEncoder();
            ElapsedTime clock = new ElapsedTime();

            telemetry.setMsTransmissionInterval(100);
            telemetry.addLine("Left stick: field-relative drive | Right stick X: turn");
            telemetry.addLine("Drive starts with 90 degrees clockwise offset | A: zero driver heading");
            telemetry.addLine("LB: toggle intake | Hold RB: outtake");
            telemetry.addLine("Gamepad2 LB/RB: manual turret left/right | Both: stop/clear fault");
            telemetry.addLine("Gamepad2 D-pad Up: toggle auto aim | D-pad Down: zero turret and restart auto aim");
            telemetry.addLine("Gamepad2 A: home turret right at 0.2 until magnet; stops with auto aim off");
            telemetry.addData("Left turret connection", leftTurretServo.getConnectionInfo());
            telemetry.addData("Right turret connection", rightTurretServo.getConnectionInfo());
            telemetry.addLine("X: toggle flywheels on/off | B: toggle intake up/down | Hold Y: open blocker");
            telemetry.addLine("Intake starts DOWN; intake uses full power, outtake uses half power.");
            telemetry.addLine("D-pad Left: toggle flower up/down; flower starts UP.");
            telemetry.addLine("Opponent red balls trigger outtake for at least 0.5 seconds and while visible.");
            telemetry.addLine("Other colors raise the intake after " + ColorConfirmation.REQUIRED_SECONDS + " seconds.");
            telemetry.addLine("Color lost: lower intake | B: manual intake toggle | Y: blocker only.");
            telemetry.addLine("LB/RB run rollers with the intake UP or DOWN. Held RB overrides intake.");
            telemetry.addLine("Keep robot still during INIT for odometry calibration.");
            telemetry.update();
            while (opModeInInit()) {
                if (!sampleSensors()) return;
                Pose2D pose = odo.getPosition();
                telemetry.addLine("INIT: keep robot still until odometry calibration finishes.");
                telemetry.addData("Auto handoff", handoffStatus);
                if (savedAutoState == null) {
                    telemetry.addLine("Point turret straight ahead (0 degrees) before START.");
                } else {
                    telemetry.addData("Saved turret angle (Degrees)", "%.2f", savedAutoState.turretAngleDegrees);
                    telemetry.addData("Saved state age (s)", "%.1f",
                            (System.currentTimeMillis() - savedAutoState.savedAtMillis) / 1000.0);
                    telemetry.addLine("Leave robot and turret at their autonomous ending positions.");
                }
                telemetry.addLine("START establishes the turret reference, then aims at the goal at 0.3.");
                telemetry.addData("Odometry status", odo.getDeviceStatus());
                telemetry.addData("Starting field pose applied", startingPose.initialized);
                telemetry.addData("Distance (m) X", "%.3f", pose.getX(DistanceUnit.METER));
                telemetry.addData("Distance (m) Y", "%.3f", pose.getY(DistanceUnit.METER));
                telemetry.addData("Heading (Degrees)", "%.1f", pose.getHeading(AngleUnit.DEGREES));
                double idealTheta = calculateAndReportTurretTarget(pose);
                addTurretTelemetry(turret, idealTheta);
                sampleShooterDiagnostics(frontTicksPerSecondPerRPM, backTicksPerSecondPerRPM);
                writeDiagnostics("SAMPLE", false);
                telemetry.addData("Battery (V)", "%.2f", diagnosticBatteryVoltage);
                telemetry.addData("Turret CSV", diagnosticLog.status());
                telemetry.update();
                idle();
            }
            waitForStart();
            if (isStopRequested()) return;
            // Capture fresh pose/encoder samples together, never an old INIT encoder reading.
            if (!sampleSensors()) return;
            turret.onStart(sampledTurretTicks, clock.seconds(), gamepad2.dpad_up, gamepad2.dpad_down,
                    gamepad2.a, savedAutoState);
            calculateAndReportTurretTarget(odo.getPosition());
            diagnosticPhase = "ACTIVE";
            sampleShooterDiagnostics(frontTicksPerSecondPerRPM, backTicksPerSecondPerRPM);
            writeDiagnostics("START", true);

            intakeLeft.setPosition(INTAKE_LEFT_DOWN_POSITION);
            intakeRight.setPosition(INTAKE_RIGHT_DOWN_POSITION);

            // A held while pressing START must be released/re-pressed to zero the driver heading.
            boolean previousA = gamepad1.a, previousX = false;
            // A held D-pad Left at START must be released before the first flower toggle.
            boolean previousFlowerToggle = gamepad1.dpad_left;
            boolean flowerUp = true;
            DriverHeading driverHeading = new DriverHeading();
            boolean flywheelsEnabled = false;
            IntakeControl intake = new IntakeControl();
            BallRejection rejection = new BallRejection();
            float[] hsv = new float[3];
            RollerControl rollers = new RollerControl(gamepad1.left_bumper);

            while (opModeIsActive()) {
                boolean a = gamepad1.a;
                boolean b = gamepad1.b;
                boolean x = gamepad1.x;
                boolean y = gamepad1.y;
                boolean leftBumper = gamepad1.left_bumper;
                boolean rightBumper = gamepad1.right_bumper;
                boolean toggleTracking = gamepad2.dpad_up;
                boolean zeroTurret = gamepad2.dpad_down;
                boolean homeTurret = gamepad2.a;
                boolean toggleFlower = gamepad1.dpad_left;
                boolean turretLeft = gamepad2.left_bumper;
                boolean turretRight = gamepad2.right_bumper;

                if (!sampleSensors()) return;
                blockServo.setPosition(y ? BLOCK_OPEN_POSITION : BLOCK_CLOSED_POSITION);
                diagnosticBlockerOpen = y;
                if (toggleFlower && !previousFlowerToggle) {
                    flowerUp = !flowerUp;
                    flowerServo.setPosition(flowerUp ? FLOWER_UP_POSITION : FLOWER_DOWN_POSITION);
                }
                if (!startingPose.initialized) {
                    // Only field-relative drive/aim need the starting pose. Keep
                    // mechanism inputs and turret recovery available while waiting.
                    telemetry.addLine("Keep robot still: waiting for starting field pose.");
                }
                Pose2D pose = odo.getPosition();
                boolean driverHeadingChanged = a && !previousA;
                if (driverHeadingChanged) {
                    driverHeading.reset(pose);
                }

                double heading = driverHeading.radians(pose);
                double fieldForward = -gamepad1.left_stick_y;
                double fieldRight = gamepad1.left_stick_x;
                double robotForward = fieldForward * Math.cos(heading)
                        - fieldRight * Math.sin(heading);
                double robotRight = fieldForward * Math.sin(heading)
                        + fieldRight * Math.cos(heading);
                if (startingPose.initialized) {
                    drive(robotForward, robotRight, gamepad1.right_stick_x);
                } else {
                    drive(0.0, 0.0, 0.0);
                }

                NormalizedRGBA colors = colorSensor.getNormalizedColors();
                float peak = Math.max(colors.red, Math.max(colors.green, colors.blue));
                int red = scaleColorChannel(colors.red, peak);
                int green = scaleColorChannel(colors.green, peak);
                int blue = scaleColorChannel(colors.blue, peak);
                boolean colorDetected = detectsColor(colors);
                BallColor ballColor = BallColor.classify(colorDetected, red, green, blue, hsv);
                boolean opponentDetected = ballColor == OPPONENT_COLOR;
                double ballSampleTime = clock.seconds();
                intake.update(colorDetected && !opponentDetected, ballSampleTime, b);
                double indicatorPosition = ballColor.indicatorPosition(intake.colorConfirmed ? RGB_GREEN : RGB_PURPLE);
                for (ServoImplEx indicator : indicators) {
                    indicator.setPosition(indicatorPosition);
                }

                double rollerPower = rejection.rollerPower(opponentDetected, ballSampleTime,
                        rollers.update(leftBumper, rightBumper), OUTTAKE_ROLLER_POWER);
                rollLeft.setPower(rollerPower);
                rollRight.setPower(rollerPower);
                diagnosticRollerPower = rollerPower;
                intakeLeft.setPosition(intake.intakeUp ? INTAKE_LEFT_UP_POSITION : INTAKE_LEFT_DOWN_POSITION);
                intakeRight.setPosition(intake.intakeUp ? INTAKE_RIGHT_UP_POSITION : INTAKE_RIGHT_DOWN_POSITION);

                double idealTheta = calculateAndReportTurretTarget(pose);
                GoBildaPinpointDriver.DeviceStatus odoStatus = odo.getDeviceStatus();
                OdometryHealth odometry = OdometryHealth.UNAVAILABLE;
                if (startingPose.initialized) {
                    if (odoStatus == GoBildaPinpointDriver.DeviceStatus.READY) odometry = OdometryHealth.READY;
                    else if (odoStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) odometry = OdometryHealth.BAD_READ;
                }
                boolean turretZeroed = zeroTurret && !turret.previousZero;
                double turretPower = turret.update(sampledTurretTicks, clock.seconds(),
                        odometry,
                        idealTheta, toggleTracking, zeroTurret, turretLeft, turretRight,
                        homeTurret, sampledMagnetDetected,
                        turretSettings());
                // Both CR servos drive one turret and share the same controller output.
                leftTurretServo.setPower(turretPower);
                rightTurretServo.setPower(turretPower);
                diagnosticPower = turretPower;

                if (x && !previousX) {
                    flywheelsEnabled = !flywheelsEnabled;
                }
                double frontFlywheelTargetRpm = flywheelsEnabled ? FLY_FRONT_TARGET_RPM : 0.0;
                double backFlywheelTargetRpm = flywheelsEnabled ? FLY_BACK_TARGET_RPM : 0.0;
                if (flywheelsEnabled) {
                    flyFront.setVelocity(frontFlywheelTargetRpm * frontTicksPerSecondPerRPM);
                    flyBack.setVelocity(backFlywheelTargetRpm * backTicksPerSecondPerRPM);
                } else {
                    flyFront.setPower(0.0);
                    flyBack.setPower(0.0);
                }
                if (diagnosticFlywheelsEnabled != flywheelsEnabled
                        || diagnosticFrontTargetRpm != frontFlywheelTargetRpm
                        || diagnosticBackTargetRpm != backFlywheelTargetRpm) {
                    flywheelsInBandSince = Double.NaN;
                    diagnosticFlywheelsReady = false;
                }
                diagnosticFlywheelsEnabled = flywheelsEnabled;
                diagnosticFrontTargetRpm = frontFlywheelTargetRpm;
                diagnosticBackTargetRpm = backFlywheelTargetRpm;
                sampleShooterDiagnostics(frontTicksPerSecondPerRPM, backTicksPerSecondPerRPM);
                if (driverHeadingChanged) writeDiagnostics("DRIVER_HEADING_RESET", true);
                writeDiagnostics(turretZeroed ? "TURRET_ZERO_RESET" : "SAMPLE", turretZeroed);

                telemetry.addData("Color detected", colorDetected);
                telemetry.addData("Ball color", ballColor);
                telemetry.addData("Ball confirmed (" + ColorConfirmation.REQUIRED_SECONDS + " seconds)", intake.colorConfirmed);
                telemetry.addData("Ball RGB (0-255, peak-scaled)", "R %d | G %d | B %d", red, green, blue);
                telemetry.addData("Intake", intake.intakeUp ? "UP" : "DOWN");
                telemetry.addData("Flower (D-pad Left)", flowerUp ? "UP" : "DOWN");
                telemetry.addData("Auto intake raise", intake.autoRaiseArmed ? "Ready for next ball" : "Waiting for sensor to clear");
                telemetry.addData("Intake rollers toggled on", rollers.intakeEnabled);
                telemetry.addLine("LB: toggle intake rollers | Hold RB: outtake");
                telemetry.addData("Distance (m) X", "%.3f", pose.getX(DistanceUnit.METER));
                telemetry.addData("Distance (m) Y", "%.3f", pose.getY(DistanceUnit.METER));
                telemetry.addData("Heading (Degrees)", "%.1f", pose.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Driver heading (Degrees)", "%.1f", Math.toDegrees(heading));
                addTurretTelemetry(turret, idealTheta);
                telemetry.addData("Turret CSV", diagnosticLog.status());
                telemetry.addData("Odometry status", odo.getDeviceStatus());
                telemetry.addLine("Gamepad1 A: zero driver heading | Gamepad2 D-pad Up: toggle auto aim / off-on to retry");
                telemetry.addLine("Gamepad2 D-pad Down: set current turret position to 0 degrees and restart auto aim");
                telemetry.addLine("Gamepad2 A: home right to magnet at 0.2; LB/RB or D-pad cancels homing");
                if ("REAR_TRAVEL_PAUSE".equals(turret.controller.phase)) {
                    telemetry.addLine("Auto aim waiting for goal to clear rear limit; then returns through allowed travel automatically.");
                }
                if ("WAITING_FOR_ODOMETRY".equals(turret.controller.phase)) {
                    telemetry.addLine("Auto aim paused for a Pinpoint bad read; resumes after two good readings.");
                }
                telemetry.addLine("Gamepad2 LB/RB: manual (cancels auto) | Both: stop/clear fault");
                telemetry.addData("Turret LB / RB", "%b / %b", turretLeft, turretRight);
                telemetry.addData("Turret commanded power (both servos)", "%.2f", turretPower);
                telemetry.addData("Battery (V)", "%.2f", diagnosticBatteryVoltage);
                telemetry.addData("Shooter", !flywheelsEnabled ? "OFF"
                        : diagnosticFlywheelsReady ? "Flywheels ready" : "Waiting for flywheel speed");
                telemetry.addData("Front wheel RPM (actual / target)", "%.0f / %.0f",
                        diagnosticFrontRpm, frontFlywheelTargetRpm);
                telemetry.addData("Rear wheel RPM (actual / target)", "%.0f / %.0f",
                        diagnosticBackRpm, backFlywheelTargetRpm);
                telemetry.update();

                previousA = a;
                previousX = x;
                previousFlowerToggle = toggleFlower;
                idle();
            }
        } catch (RuntimeException failure) {
            writeDiagnostics("EXCEPTION: " + failure, true);
            throw failure;
        } finally {
            try {
                leftTurretServo.setPower(0.0);
                rightTurretServo.setPower(0.0);
                diagnosticPower = 0.0;
                for (DcMotor motor : allMotors) {
                    motor.setPower(0.0);
                }
                diagnosticFlywheelsEnabled = false;
                diagnosticFlywheelsReady = false;
                diagnosticFrontTargetRpm = 0;
                diagnosticBackTargetRpm = 0;
                diagnosticRollerPower = 0;
                blockServo.setPosition(BLOCK_CLOSED_POSITION);
                diagnosticBlockerOpen = false;
                for (ServoImplEx indicator : indicators) {
                    indicator.setPosition(RGB_OFF);
                }
            } finally {
                diagnosticPhase = "STOPPED";
                writeDiagnostics("STOP", true);
                if (diagnosticLog != null) diagnosticLog.close();
            }
        }
    }

    private double calculateAndReportTurretTarget(Pose2D pose) {
        diagnosticPose = pose;
        double robotX = pose.getX(DistanceUnit.MM);
        double robotY = pose.getY(DistanceUnit.MM);
        // Use the odometry heading in radians for trig; the drive offset is separate.
        double currentHeading = pose.getHeading(AngleUnit.RADIANS);
        TurretTarget target = new TurretTarget(robotX, robotY, currentHeading);
        FieldGoal goal = target.goal;
        diagnosticTarget = target.idealTheta;
        diagnosticGoal = goal;

        telemetry.addData("Field robot X / Y (mm)", "%.1f / %.1f", robotX, robotY);
        telemetry.addData("Selected goal", goal == FieldGoal.redBackGoal ? "Back" : "Front");
        telemetry.addData("Goal X / Y (mm)", "%.1f / %.1f", goal.xMm, goal.yMm);
        telemetry.addData("Turret pivot X / Y (mm)", "%.1f / %.1f", target.pivotX, target.pivotY);
        telemetry.addData("Turret desired angle (Degrees)", "%.2f", target.idealTheta);
        return target.idealTheta;
    }

    /** Driver reference affects joystick translation only; odometry and turret aim retain their field frame. */
    static final class DriverHeading {
        // Start in the blue-side frame: forward stick points 90 degrees clockwise in the field.
        private double offsetRadians = Math.PI / 2;

        void reset(Pose2D pose) {
            // Make the current robot direction driver-forward without changing its field pose.
            offsetRadians = -pose.getHeading(AngleUnit.RADIANS);
        }

        double radians(Pose2D pose) {
            return pose.getHeading(AngleUnit.RADIANS) + offsetRadians;
        }
    }

    /** Goal points in the symmetric alliance-relative field frame, measured in millimeters. */
    static final class FieldGoal {
        // Both alliances use the red coordinates; the blue starting frame is rotated with its side.
        // Front is the pair of dots nearest the bottom wall in the arena diagram.
        private static final FieldGoal redFrontGoal = new FieldGoal(1433.0, -1494.0);
        private static final FieldGoal redBackGoal = new FieldGoal(2241.0, -1500.0);

        static FieldGoal forRobotX(double fieldXMM) {
            // Exactly on midfield still uses front, matching the original TeleOp.
            return fieldXMM > GOAL_SWITCH_X_MM ? redBackGoal : redFrontGoal;
        }

        final double xMm, yMm;

        FieldGoal(double xMm, double yMm) {
            this.xMm = xMm;
            this.yMm = yMm;
        }
    }

    /** Field distances in mm; CCW heading in radians; clockwise turret target in degrees. */
    static final class TurretTarget {
        final FieldGoal goal;
        final double pivotX, pivotY, idealTheta;

        TurretTarget(double robotX, double robotY, double currentHeading) {
            // Select by the robot's arena X, not the offset turret pivot.
            goal = FieldGoal.forRobotX(robotX);
            pivotX = robotX - TURRET_OFFSET_X_MM * Math.cos(currentHeading);
            pivotY = robotY - TURRET_OFFSET_X_MM * Math.sin(currentHeading);
            double diffX = goal.xMm - pivotX;
            double diffY = goal.yMm - pivotY;
            double degrees = Math.toDegrees(currentHeading - Math.atan2(diffY, diffX));
            // Normalize only the desired angle. Invalid/coincident positions cannot define aim.
            idealTheta = !Double.isFinite(diffX) || !Double.isFinite(diffY)
                    || !Double.isFinite(degrees) || Math.hypot(diffX, diffY) < 1e-6
                    ? Double.NaN : ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        }
    }

    private void configureTurretEncoder() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            if (hub.isParent()) {
                batteryVoltageHub = hub;
            } else {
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

    /** Returns false when the OpMode should proceed directly to shutdown. */
    private boolean sampleSensors() {
        if (isStopRequested()) return false;
        diagnosticEncoderValid = false;
        // Refresh even if a previous OpMode left MANUAL bulk caching enabled.
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odo.update();
        if (startingPose.shouldApply(odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY,
                pinpointStartupClock.seconds())) {
            odo.setPosition(startingPose.pose());
            // setPosition writes the device; getPosition remains cached until update.
            odo.update();
            Pose2D readback = odo.getPosition();
            startingPose.confirm(odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY,
                    readback.getX(DistanceUnit.MM), readback.getY(DistanceUnit.MM),
                    readback.getHeading(AngleUnit.DEGREES));
        }
        diagnosticPose = odo.getPosition();
        diagnosticOdometryStatus = odo.getDeviceStatus().toString();
        LynxModule.BulkData encoderData = turretEncoderHub.getBulkData();
        if (encoderData.isFake()) {
            // The SDK can return placeholder data when STOP interrupts the bulk read.
            if (isStopRequested()) {
                writeDiagnostics("ENCODER_READ_INTERRUPTED_AT_STOP", true);
                return false;
            }
            writeDiagnostics("ENCODER_READ_FAILED", true);
            throw new IllegalStateException("Turret encoder read failed; stopping OpMode.");
        }
        sampledTurretTicks = encoderData.getMotorCurrentPosition(TURRET_ENCODER_PORT);
        sampledMagnetDetected = !turretMagnet.getState();
        diagnosticEncoderValid = true;
        return !isStopRequested();
    }

    /** Share one set of measurements between the Driver Station and the CSV. */
    private void sampleShooterDiagnostics(double frontScale, double backScale) {
        double now = diagnosticClock.seconds();
        if (isStopRequested() || now - diagnosticShooterSampleAt < SHOOTER_SAMPLE_INTERVAL_S) return;

        diagnosticFrontRpm = flyFront.getVelocity() / frontScale;
        diagnosticBackRpm = flyBack.getVelocity() / backScale;
        double voltage = batteryVoltageHub == null ? Double.NaN : batteryVoltageHub.getInputVoltage(VoltageUnit.VOLTS);
        // The Hub SDK can return zero as a placeholder when a voltage read fails.
        diagnosticBatteryVoltage = Double.isFinite(voltage) && voltage > 0 ? voltage : Double.NaN;
        diagnosticShooterSampleAt = now;

        boolean inBand = diagnosticFlywheelsEnabled && diagnosticFrontTargetRpm != 0 && diagnosticBackTargetRpm != 0
                && Math.abs(diagnosticFrontRpm - diagnosticFrontTargetRpm) <= FRONT_READY_TOLERANCE_RPM
                && Math.abs(diagnosticBackRpm - diagnosticBackTargetRpm) <= BACK_READY_TOLERANCE_RPM;
        if (!inBand) flywheelsInBandSince = Double.NaN;
        else if (Double.isNaN(flywheelsInBandSince)) flywheelsInBandSince = now;
        diagnosticFlywheelsReady = now - flywheelsInBandSince >= SHOOTER_READY_HOLD_S;
    }

    /** Log cached samples only; diagnostics must not issue extra hardware reads. */
    private void writeDiagnostics(String event, boolean force) {
        if (diagnosticLog == null) return;
        double x = diagnosticPose == null ? Double.NaN : diagnosticPose.getX(DistanceUnit.MM);
        double y = diagnosticPose == null ? Double.NaN : diagnosticPose.getY(DistanceUnit.MM);
        double heading = diagnosticPose == null ? Double.NaN : diagnosticPose.getHeading(AngleUnit.DEGREES);
        double now = diagnosticClock.seconds();
        diagnosticLog.record(now, event, turret.state(), force,
                diagnosticPhase, x, y, x, y, heading,
                diagnosticGoal.xMm, diagnosticGoal.yMm, sampledTurretTicks, diagnosticEncoderValid,
                turret.referenceTicks, turret.signedTicks, turret.referenceAngleDegrees,
                turret.referenceEstablished, startingPose.initialized,
                turret.angleDegrees(), diagnosticTarget, diagnosticTarget - turret.angleDegrees(), diagnosticPower,
                turret.trackingRequested, turret.trackingActive, diagnosticOdometryStatus,
                isStopRequested(), Thread.currentThread().isInterrupted(),
                gamepad2.left_bumper, gamepad2.right_bumper, gamepad2.dpad_up, gamepad1.a,
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                TURRET_P, TURRET_I, TURRET_D, TURRET_F, TURRET_MIN_SPEED, TURRET_MAX_SPEED,
                TURRET_TOLERANCE_DEGREES, turret.controller.getVelocity(), turret.controller.phase,
                SmoothTurretController.START_POWER, SmoothTurretController.START_PULSE_SECONDS,
                SmoothTurretController.COAST_LOOKAHEAD_SECONDS,
                diagnosticFlywheelsEnabled, diagnosticRollerPower, diagnosticBlockerOpen,
                diagnosticBatteryVoltage, diagnosticFrontRpm, diagnosticBackRpm,
                diagnosticFrontTargetRpm, diagnosticBackTargetRpm, now - diagnosticShooterSampleAt,
                diagnosticFlywheelsReady, gamepad2.dpad_down, gamepad2.a, sampledMagnetDetected,
                turret.homing, TURRET_MAGNET_ANGLE_DEGREES);
    }

    /** Automatic 20 Hz CSV, plus immediate state changes/events. I/O errors never stop driving. */
    static final class CsvLog {
        static final String HEADER = "elapsed_s,unix_time_ms,event,turret_state,phase,"
                + "local_x_mm,local_y_mm,field_x_mm,field_y_mm,heading_ccw_deg,goal_x_mm,goal_y_mm,"
                + "raw_encoder_ticks,encoder_read_valid,reference_ticks,signed_ticks,reference_cw_deg,"
                + "reference_established,starting_pose_confirmed,turret_cw_deg,target_cw_deg,error_deg,"
                + "commanded_power,auto_requested,tracking_active,odometry_status,stop_requested,thread_interrupted,"
                + "g2_left_bumper,g2_right_bumper,g2_dpad_up,g1_a_reset_driver_heading,drive_forward,drive_right,drive_turn,"
                + "turret_p,turret_i,turret_d,turret_f,min_power,max_power,tolerance_deg,"
                + "turret_velocity_deg_s,motion_phase,start_power,start_pulse_s,coast_lookahead_s,"
                + "flywheels_enabled,roller_power,blocker_open,"
                + "battery_voltage_v,fly_front_rpm,fly_back_rpm,fly_front_target_rpm,fly_back_target_rpm,"
                + "shooter_sample_age_s,flywheels_ready,g2_dpad_down,g2_a_home,magnet_detected,homing,magnet_angle_deg";
        private static final int DETAIL_COLUMNS = HEADER.split(",").length - 4;
        private Writer writer;
        private File file;
        private String error;
        private long rows;
        private double lastWrite = Double.NEGATIVE_INFINITY;
        private double lastFlush = Double.NEGATIVE_INFINITY;
        private String lastState = "";
        private String lastInputs = "";

        CsvLog(File directory) {
            try {
                if (!directory.isDirectory() && !directory.mkdirs()) {
                    throw new IOException("Cannot create " + directory);
                }
                file = File.createTempFile("tracking-" + System.currentTimeMillis() + "-", ".csv", directory);
                writer = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8));
                writeHeader();
            } catch (IOException failure) {
                fail(failure);
            }
        }

        // Injectable writer keeps the real CSV implementation testable without Android hardware.
        CsvLog(Writer writer) {
            this.writer = writer;
            try { writeHeader(); } catch (IOException failure) { fail(failure); }
        }

        private void writeHeader() throws IOException {
            writer.write(HEADER + "\n");
            writer.flush();
        }

        void record(double now, String event, String state, boolean force, Object... values) {
            if (writer == null) return;
            if (values.length != DETAIL_COLUMNS) {
                fail(new IOException("CSV column mismatch: " + values.length + " instead of " + DETAIL_COLUMNS));
                return;
            }
            // Capture control and mechanism changes even inside the normal 50 ms interval.
            String inputs = values[24] + "/" + values[25]
                    + "/" + values[26] + "/" + values[27] + "/" + values[43] + "/" + values[44] + "/" + values[45]
                    + "/" + values[52] + "/" + values[53] + "/" + values[54]
                    + "/" + values[55] + "/" + values[56] + "/" + values[57];
            // Targets change every loop; a different number in "PIDF to ... degrees" is not
            // a state transition. Preserve the full text in the CSV without flushing every loop.
            String stateCategory = state.startsWith("PIDF to ") ? "PIDF"
                    : state.startsWith("Bang-bang to ") ? "Bang-bang" : state;
            boolean changed = !stateCategory.equals(lastState) || !inputs.equals(lastInputs);
            if (!force && !changed && now - lastWrite < 0.05) return;
            StringBuilder row = new StringBuilder();
            appendCell(row, now);
            appendCell(row, System.currentTimeMillis());
            appendCell(row, event);
            appendCell(row, state);
            for (Object value : values) appendCell(row, value);
            row.append('\n');
            try {
                writer.write(row.toString());
                rows++;
                lastWrite = now;
                lastState = stateCategory;
                lastInputs = inputs;
                if (force || changed || now - lastFlush >= 1.0) {
                    writer.flush();
                    lastFlush = now;
                }
            } catch (IOException failure) {
                fail(failure);
            }
        }

        private static void appendCell(StringBuilder row, Object value) {
            if (row.length() > 0) row.append(',');
            String text = String.valueOf(value);
            if (text.contains(",") || text.contains("\"") || text.contains("\n") || text.contains("\r")) {
                row.append('"').append(text.replace("\"", "\"\"")).append('"');
            } else {
                row.append(text);
            }
        }

        private void fail(IOException failure) {
            error = failure.toString();
            if (writer != null) {
                try { writer.close(); } catch (IOException ignored) { }
                writer = null;
            }
        }

        void close() {
            if (writer == null) return;
            try { writer.close(); } catch (IOException failure) { error = failure.toString(); }
            writer = null;
        }

        String status() {
            return error != null ? "LOGGING FAILED: " + error
                    : (file == null ? "CSV" : file.getName()) + " (" + rows + " rows)";
        }
    }

    /** Startup-only initialization; never reapplies the pose after driving. */
    static final class StartingPose {
        private boolean initialized;
        private double xMm = START_X_MM, yMm = START_Y_MM, headingDegrees;

        void restore(AutoTeleopState state) {
            xMm = state.xMm;
            yMm = state.yMm;
            headingDegrees = state.headingDegrees;
            initialized = false;
        }

        Pose2D pose() {
            return new Pose2D(DistanceUnit.MM, xMm, yMm, AngleUnit.DEGREES, headingDegrees);
        }

        boolean isInitialized() {
            return initialized;
        }

        boolean shouldApply(boolean ready, double secondsSinceReset) {
            // SDK documents ~0.25 s calibration. Wait at least 0.5 s AND READY,
            // so a stale READY immediately after the reset command cannot qualify.
            return !initialized && ready && secondsSinceReset >= 0.5;
        }

        void confirm(boolean ready, double xMM, double yMM, double headingDegrees) {
            initialized |= ready && Math.abs(xMM - xMm) <= 1.0
                    && Math.abs(yMM - yMm) <= 1.0
                    && Math.abs(AngleUnit.normalizeDegrees(headingDegrees - this.headingDegrees)) <= 0.5;
        }
    }

    private void addTurretTelemetry(TurretTracking turret, double idealTheta) {
        telemetry.addData("Turret auto requested", turret.trackingRequested);
        telemetry.addData("Turret magnet detected", sampledMagnetDetected);
        telemetry.addData("Turret magnet angle (Degrees)", TURRET_MAGNET_ANGLE_DEGREES);
        telemetry.addData("Turret reference", turret.referenceEstablished
                ? turret.referenceSource : "Not captured");
        telemetry.addData("Turret state", turret.state());
        telemetry.addData("Turret angle (Degrees)", "%.2f", turret.angleDegrees());
        telemetry.addData("Turret velocity (deg/s)", "%.2f", turret.controller.getVelocity());
        telemetry.addData("Turret motion phase", turret.controller.phase);
        telemetry.addData("Turret aim error (Degrees)", "%.2f", idealTheta - turret.angleDegrees());
        telemetry.addData("Turret encoder ticks (from reference)", turret.signedTicks);
        telemetry.addData("Turret controller target (Degrees)", "%.2f", turret.controller.getTargetDegrees());
        telemetry.addData("Turret P / I / D / F", "%.5f / %.5f / %.5f / %.3f",
                TURRET_P, TURRET_I, TURRET_D, TURRET_F);
        telemetry.addData("Turret min / max speed (power)", "%.3f / %.3f",
                TURRET_MIN_SPEED, TURRET_MAX_SPEED);
        telemetry.addData("Turret tolerance (+/- degrees)", "%.2f", TURRET_TOLERANCE_DEGREES);
    }

    /** Hardware-independent input handling around the existing turret controller. */
    static final class TurretTracking {
        private static final double TICKS_PER_DEGREE = 8192.0 * (90.0 / 24.0) / 360.0;
        final SmoothTurretController controller = new SmoothTurretController();
        private boolean startupGoalMove;
        private String referenceSource = "Not captured";
        private int referenceTicks;
        private double referenceAngleDegrees = Double.NaN;
        private long signedTicks;
        private boolean started;
        private boolean referenceEstablished;
        private boolean trackingRequested;
        private boolean trackingActive;
        private boolean previousToggle;
        private boolean previousZero;
        private boolean previousHome;
        private boolean homing;

        /** Restore the saved angle (or capture straight-ahead zero), then aim at the goal. */
        void onStart(int rawTicks, double now, boolean toggleHeld, boolean zeroHeld) {
            onStart(rawTicks, now, toggleHeld, zeroHeld, false, null);
        }

        void onStart(int rawTicks, double now, boolean toggleHeld, boolean zeroHeld,
                     boolean homeHeld, AutoTeleopState savedState) {
            if (started) return;
            previousToggle = toggleHeld;
            previousZero = zeroHeld;
            previousHome = homeHeld;
            started = true;
            setReference(rawTicks, savedState == null ? 0.0 : savedState.turretAngleDegrees, now);
            referenceSource = savedState == null ? "START straight-ahead zero" : "AutoV1 saved angle";
            trackingRequested = true;
            startupGoalMove = true;
        }

        private void zeroReference(int rawTicks, double now) {
            setReference(rawTicks, 0.0, now);
        }

        private void setReference(int rawTicks, double angleDegrees, double now) {
            referenceTicks = rawTicks;
            referenceAngleDegrees = angleDegrees;
            signedTicks = 0;
            referenceEstablished = true;
            trackingActive = false;
            controller.rebase(angleDegrees, 0, now);
        }

        double update(int rawTicks, double now, OdometryHealth odometry, double idealTheta,
                      boolean toggle, boolean zero, boolean manualLeft, boolean manualRight,
                      boolean home, boolean magnetDetected,
                      TurretAimController.Settings settings) {
            // Without a valid START reference neither aim nor physical travel limits are known.
            if (!started || !referenceEstablished) return 0.0;
            signedTicks = (long) rawTicks - referenceTicks;
            boolean togglePressed = toggle && !previousToggle;
            boolean zeroPressed = zero && !previousZero;
            boolean homePressed = home && !previousHome;
            previousToggle = toggle;
            previousZero = zero;
            previousHome = home;

            if (zeroPressed) {
                homing = false;
                startupGoalMove = false;
                zeroReference(rawTicks, now);
                referenceSource = "D-pad Down straight-ahead zero";
                trackingRequested = true;
                // Stop for the reset sample; resume aim with fresh controller history next loop.
                return 0.0;
            }

            if (homing && (togglePressed || manualLeft || manualRight)) {
                homing = false;
                controller.rebase(angleDegrees(), signedTicks, now);
            }
            if (homePressed && !togglePressed && !manualLeft && !manualRight) {
                startupGoalMove = false;
                trackingRequested = trackingActive = false;
                controller.rebase(angleDegrees(), signedTicks, now);
                homing = true;
            }
            if (homing) {
                double magnetAngle = TURRET_MAGNET_ANGLE_DEGREES;
                if (!Double.isFinite(magnetAngle) || Math.abs(magnetAngle) > TURRET_LIMIT_DEGREES) {
                    homing = false;
                    return controller.fail("Set a valid TURRET_MAGNET_ANGLE_DEGREES before homing");
                }
                if (magnetDetected) {
                    homing = false;
                    setReference(rawTicks, magnetAngle, now);
                    referenceSource = "Gamepad2 A magnet reference";
                    controller.phase = "MAGNET_HOMED";
                    // Remain stopped until an explicit manual or auto-aim command.
                    return 0.0;
                }
                // Use the existing direction, stall and travel checks at a fixed +0.2 power.
                double power = controller.update(angleDegrees(), signedTicks, now,
                        true, false, HOMING_SETTINGS, false, odometry, idealTheta);
                if (controller.fault != null || "TRAVEL_LIMIT".equals(controller.phase)) homing = false;
                else controller.phase = "HOMING_RIGHT";
                return power;
            }

            if (togglePressed || manualLeft || manualRight) {
                // Driver intervention ends the initial constant-power goal movement.
                if (startupGoalMove) {
                    startupGoalMove = false;
                    controller.rebase(angleDegrees(), signedTicks, now);
                }
                if (togglePressed) trackingRequested = !trackingRequested;
            }
            // Preserve manual directions: LB negative (left), RB positive (right).
            // Any manual input leaves auto off until D-pad Up explicitly resumes it.
            if (manualLeft || manualRight) trackingRequested = false;
            // Let the controller see bad reads even when auto is first enabled during one.
            // Otherwise the first READY sample could bypass the recovery confirmation.
            trackingActive = trackingRequested;
            double power = controller.update(angleDegrees(), signedTicks, now,
                    manualRight, manualLeft, settings,
                    trackingActive, odometry, idealTheta, startupGoalMove);
            if (startupGoalMove && "ALIGNED".equals(controller.phase)) {
                startupGoalMove = false;
            }
            return power;
        }

        double angleDegrees() {
            // Do not wrap this angle: it also enforces the physical +/-190 degree limits.
            return referenceAngleDegrees + signedTicks / TICKS_PER_DEGREE;
        }

        String state() {
            if (!started) return "Waiting for START turret reference";
            if (!referenceEstablished) return "Turret zero not captured";
            return controller.getState();
        }
    }

    enum OdometryHealth { READY, BAD_READ, UNAVAILABLE }

    /** V3 pulse/approach controller with automatic recovery from read and rear-travel pauses. */
    static final class SmoothTurretController {
        static final double DEFAULT_P = 0.0075;
        static final double DEFAULT_D = 0.0015;
        static final double DEFAULT_MAX_POWER = 0.35;
        static final double START_POWER = 0.20;
        static final double START_PULSE_SECONDS = 0.06;
        static final double COAST_LOOKAHEAD_SECONDS = 0.10;
        private static final double FINE_START_POWER = 0.15;
        private static final double FINE_START_PULSE_SECONDS = 0.025;
        private static final double FULL_START_DISTANCE_DEGREES = 7.0;
        private static final double FULL_APPROACH_DISTANCE_DEGREES = 18.0;
        private static final double RESTART_INTERVAL_SECONDS = 0.20;
        private static final double REST_SPEED_DEG_S = 5.0;
        private static final double ALIGNMENT_HYSTERESIS_DEGREES = 0.75;
        private static final double REAR_PAUSE_DEGREES = 175.0;
        private static final double REAR_RESUME_DEGREES = 170.0;
        private static final double REAR_RECOVERY_SECONDS = 0.25;
        private static final double STALL_SECONDS = 1.0;
        private static final long PROGRESS_TICKS = 20; // About 0.23 turret degrees, above one-tick noise.
        private static final double WRONG_DIRECTION_SECONDS = 0.15;
        private static final double WRONG_DIRECTION_TICKS = TurretTracking.TICKS_PER_DEGREE;
        private static final int ODOMETRY_READY_SAMPLES = 2;
        private double lastAngle = Double.NaN, lastTime, velocity, power, targetDegrees;
        private double integralPower, previousError, previousIGain = Double.NaN;
        private double boostUntil = Double.NEGATIVE_INFINITY, nextBoostAt;
        private double boostPower;
        private long boostStartTicks;
        private double progressTime, lastForwardTime;
        private long progressTicks, furthestForwardTicks;
        private boolean previousTracking, previousPositive, previousNegative, aligned;
        private boolean hasTrackingTarget;
        private boolean rearTravelPaused;
        private double rearRecoverySince = Double.NaN, rearRecoverySide;
        private boolean waitingForOdometry;
        private int consecutiveReadySamples;
        private String fault;
        String phase = "IDLE";

        /** Discard motion history when the encoder's software zero changes. */
        void rebase(double angle, long ticks, double now) {
            resetMotion(ticks, now);
            lastAngle = angle;
            lastTime = now;
            velocity = 0.0;
            targetDegrees = angle;
            previousTracking = previousPositive = previousNegative = false;
            furthestForwardTicks = ticks;
            lastForwardTime = now;
            phase = "IDLE";
        }

        double update(double angle, long ticks, double now, boolean positive, boolean negative,
                      TurretAimController.Settings settings, boolean tracking, OdometryHealth odometry,
                      double target) {
            return update(angle, ticks, now, positive, negative, settings, tracking, odometry, target, false);
        }

        double update(double angle, long ticks, double now, boolean positive, boolean negative,
                      TurretAimController.Settings settings, boolean tracking, OdometryHealth odometry,
                      double target, boolean startupGoalMove) {
            boolean newCommand = (tracking && !previousTracking)
                    || (positive && !previousPositive) || (negative && !previousNegative);
            previousTracking = tracking;
            previousPositive = positive;
            previousNegative = negative;
            if (!settings.valid() || !Double.isFinite(angle) || !Double.isFinite(now)) {
                return fail("Invalid control settings or encoder angle");
            }
            double dt = now - lastTime;
            if (!Double.isFinite(lastAngle) || dt <= 0) velocity = 0;
            else velocity += dt / (0.035 + dt) * ((angle - lastAngle) / dt - velocity);
            lastAngle = angle;
            lastTime = now;
            if (!Double.isFinite(velocity)) return fail("Invalid turret velocity");
            if (settings.i != previousIGain) integralPower = 0;
            previousIGain = settings.i;

            if (positive && negative) {
                resetMotion(ticks, now);
                phase = "CANCELLED";
                return stop();
            }
            if (newCommand) resetMotion(ticks, now);
            if (fault != null) return stop();
            if (tracking && !positive && !negative) {
                if (odometry == OdometryHealth.UNAVAILABLE) return fail("Odometry unavailable; check Pinpoint");
                if (odometry == OdometryHealth.READY && (!Double.isFinite(target) || Math.abs(target) > 180)) {
                    return fail("Tracking requires valid odometry and a distinct field point");
                }
                if (odometry == OdometryHealth.BAD_READ) {
                    waitingForOdometry = true;
                    consecutiveReadySamples = 0;
                    rearRecoverySince = Double.NaN;
                }
                if (waitingForOdometry) {
                    // A bad packet does not invalidate the START encoder reference. Stay
                    // stopped for however long it takes, then require fresh good packets.
                    // Device/calibration faults above still latch and require manual retry.
                    if (odometry == OdometryHealth.READY) consecutiveReadySamples++;
                    if (consecutiveReadySamples < ODOMETRY_READY_SAMPLES) {
                        return pauseTracking("WAITING_FOR_ODOMETRY", ticks, now);
                    }
                    waitingForOdometry = false;
                    // Waiting with power off is not a jam, even if the loop was delayed.
                    progressTicks = ticks;
                    progressTime = now;
                }
                // Stop immediately at the rear seam. Once the goal is clearly on the other
                // side for a short interval, return THROUGH THE FRONT within the travel limits.
                // Requiring error <=180 to resume would strand the stationary turret forever.
                boolean longSweep = Math.abs(target - angle) > TurretAimController.LIMIT_DEGREES;
                if (rearTravelPaused) {
                    if (Math.abs(target) > REAR_RESUME_DEGREES) {
                        rearRecoverySince = Double.NaN;
                    } else if (!longSweep) {
                        rearTravelPaused = false;
                    } else {
                        double side = Math.signum(target);
                        if (Double.isNaN(rearRecoverySince) || side != rearRecoverySide) {
                            rearRecoverySince = now;
                            rearRecoverySide = side;
                        }
                        rearTravelPaused = now - rearRecoverySince < REAR_RECOVERY_SECONDS;
                    }
                    if (!rearTravelPaused) {
                        progressTicks = ticks;
                        progressTime = now;
                    }
                } else {
                    boolean crossedSeam = hasTrackingTarget
                            && Math.abs(target - targetDegrees) > TurretAimController.LIMIT_DEGREES;
                    // After approving a return, its still-large error must not pause it again.
                    rearTravelPaused = Math.abs(target) >= REAR_PAUSE_DEGREES || crossedSeam
                            || (!hasTrackingTarget && longSweep);
                    rearRecoverySince = Double.NaN;
                }
                if (rearTravelPaused) {
                    aligned = false;
                    return pauseTracking("REAR_TRAVEL_PAUSE", ticks, now);
                }
                targetDegrees = target;
                hasTrackingTarget = true;
            }
            if (!positive && !negative && !tracking) {
                phase = "IDLE";
                boostUntil = Double.NEGATIVE_INFINITY;
                return stop();
            }
            // Evaluate the power applied since the last sample. Ignore small rebound and allow
            // time for motion to reverse after a command change or fresh forward progress.
            if (power != 0) {
                double forwardTicks = (ticks - furthestForwardTicks) * Math.signum(power);
                if (forwardTicks > 0) {
                    furthestForwardTicks = ticks;
                    lastForwardTime = now;
                } else if (forwardTicks <= -WRONG_DIRECTION_TICKS
                        && now - lastForwardTime >= WRONG_DIRECTION_SECONDS) {
                    return fail("Encoder direction disagrees with power: check ENCODER_SIGN");
                }
            }

            double requested;
            if (positive || negative) {
                phase = positive ? "MANUAL_POSITIVE" : "MANUAL_NEGATIVE";
                aligned = false;
                boostUntil = Double.NEGATIVE_INFINITY;
                integralPower = 0;
                requested = positive ? settings.manualPower : -settings.manualPower;
            } else {
                double error = targetDegrees - angle;
                double distance = Math.abs(error);
                if (distance <= settings.angleToleranceDegrees) aligned = true;
                else if (distance > settings.angleToleranceDegrees + ALIGNMENT_HYSTERESIS_DEGREES) aligned = false;
                if (aligned) {
                    phase = "ALIGNED";
                    clearBoost();
                    progressTicks = ticks;
                    progressTime = now;
                    return stop();
                }
                double towardSpeed = Math.signum(error) * velocity;
                if (boostPower * error < 0) clearBoost();
                boolean coasting = (towardSpeed > REST_SPEED_DEG_S
                        && distance <= settings.angleToleranceDegrees + towardSpeed * COAST_LOOKAHEAD_SECONDS)
                        || towardSpeed < -REST_SPEED_DEG_S;
                if (startupGoalMove) {
                    phase = "STARTUP_GOAL";
                    clearBoost();
                    integralPower = 0;
                    requested = Math.copySign(TURRET_STARTUP_GOAL_POWER, error);
                } else if (coasting) {
                    // Let existing motion settle instead of firing a full-power reverse correction.
                    phase = "COAST";
                    boostUntil = Double.NEGATIVE_INFINITY;
                    integralPower = 0;
                    requested = 0;
                } else {
                    if (towardSpeed >= REST_SPEED_DEG_S) boostUntil = Double.NEGATIVE_INFINITY;
                    if (Math.abs(velocity) < REST_SPEED_DEG_S && now >= nextBoostAt) {
                        double outsideTolerance = distance - settings.angleToleranceDegrees;
                        double fraction = Math.min(1, outsideTolerance / FULL_START_DISTANCE_DEGREES);
                        double startPower = FINE_START_POWER + (START_POWER - FINE_START_POWER) * fraction;
                        if (boostPower != 0 && Math.abs(ticks - boostStartTicks) < PROGRESS_TICKS) {
                            // Step up only when the previous pulse failed to free the mechanism.
                            startPower = Math.min(START_POWER, Math.max(startPower, Math.abs(boostPower) + 0.025));
                        }
                        boostPower = Math.copySign(startPower, error);
                        boostStartTicks = ticks;
                        boostUntil = now + FINE_START_PULSE_SECONDS
                                + (START_PULSE_SECONDS - FINE_START_PULSE_SECONDS) * fraction;
                        nextBoostAt = now + RESTART_INTERVAL_SECONDS;
                    }
                    if (now < boostUntil) {
                        phase = "BREAKAWAY";
                        integralPower = 0;
                        requested = boostPower;
                    } else {
                        phase = "APPROACH";
                        if (Math.signum(error) != Math.signum(previousError)) integralPower = 0;
                        // Keep full damping near the goal. Blend down to half farther away,
                        // where the log showed early braking followed by a long crawl.
                        double farFraction = Math.min(1, (distance - settings.angleToleranceDegrees)
                                / FULL_APPROACH_DISTANCE_DEGREES);
                        double damping = settings.d * (1 - 0.5 * farFraction);
                        double base = settings.p * error + settings.f * Math.signum(error) - damping * velocity;
                        if (dt > 0 && settings.i > 0) {
                            double candidate = clip(integralPower + settings.i * error * dt, settings.maxPower);
                            if (Math.abs(base + candidate) <= settings.maxPower
                                    || Math.signum(error) != Math.signum(base + candidate)) integralPower = candidate;
                        }
                        requested = base + integralPower;
                        // Damping may reduce power to zero; it must not trigger reverse hunting.
                        if (requested * error <= 0) requested = 0;
                        else requested = Math.copySign(Math.max(settings.minPower, Math.abs(requested)), requested);
                    }
                }
                previousError = error;
            }
            if (!Double.isFinite(requested)) return fail("Nonfinite turret PIDF output; check gains");
            requested = clip(requested, settings.maxPower);
            if ((angle >= TURRET_LIMIT_DEGREES && requested > 0)
                    || (angle <= -TURRET_LIMIT_DEGREES && requested < 0)) {
                phase = "TRAVEL_LIMIT";
                boostUntil = Double.NEGATIVE_INFINITY;
                return stop();
            }

            // This timer spans pulses, approach, and coast; zero power cannot reset a real jam.
            if (Math.abs(ticks - progressTicks) >= PROGRESS_TICKS) {
                progressTicks = ticks;
                progressTime = now;
            } else if (now - progressTime >= STALL_SECONDS) {
                return fail("No turret movement for 1 second: check command power, mechanism and encoder");
            }
            if (requested != 0 && Math.signum(requested) != Math.signum(power)) {
                furthestForwardTicks = ticks;
                lastForwardTime = now;
            }
            power = requested;
            return power;
        }

        private void resetMotion(long ticks, double now) {
            fault = null;
            aligned = false;
            hasTrackingTarget = false;
            rearTravelPaused = false;
            rearRecoverySince = Double.NaN;
            waitingForOdometry = false;
            consecutiveReadySamples = 0;
            integralPower = 0;
            previousError = 0;
            clearBoost();
            nextBoostAt = now;
            progressTicks = ticks;
            progressTime = now;
            power = 0;
        }

        private double pauseTracking(String reason, long ticks, double now) {
            phase = reason;
            clearBoost();
            nextBoostAt = now;
            progressTicks = ticks;
            progressTime = now;
            return stop();
        }

        private double fail(String message) {
            if (fault == null) fault = message;
            phase = "FAULT";
            boostUntil = Double.NEGATIVE_INFINITY;
            return stop();
        }

        private void clearBoost() {
            boostUntil = Double.NEGATIVE_INFINITY;
            boostPower = 0;
        }

        private double stop() { integralPower = 0; power = 0; return 0; }
        private static double clip(double value, double max) { return Math.max(-max, Math.min(max, value)); }
        double getTargetDegrees() { return targetDegrees; }
        double getVelocity() { return velocity; }
        String getState() {
            return fault == null ? phase : "FAULT: " + fault + " (release/re-press command to retry)";
        }
    }

    private static int scaleColorChannel(float channel, float peak) {
        return peak <= 0 ? 0 : Math.max(0, Math.min(255, Math.round(channel / peak * 255)));
    }

    /** LB toggles intake; held RB temporarily overrides it with outtake. */
    static final class RollerControl {
        private boolean previousToggle;
        boolean intakeEnabled;

        RollerControl(boolean toggleHeldAtStart) {
            previousToggle = toggleHeldAtStart;
        }

        double update(boolean toggle, boolean outtake) {
            if (toggle && !previousToggle) intakeEnabled = !intakeEnabled;
            previousToggle = toggle;
            if (outtake) return OUTTAKE_ROLLER_POWER;
            if (!intakeEnabled) return 0.0;
            return INTAKE_ROLLER_POWER;
        }
    }

    /** Confirm color to raise; loss of color lowers independently of the shooting button. */
    static final class IntakeControl {
        private final ColorConfirmation confirmation = new ColorConfirmation();
        private boolean previousDetected, previousB;
        boolean autoRaiseArmed = true;
        boolean intakeUp, colorConfirmed;

        void update(boolean detected, double now, boolean b) {
            colorConfirmed = confirmation.update(detected, now);
            if (!detected) autoRaiseArmed = true;

            if (b && !previousB) {
                // Manual toggles take priority even while the sensor still sees a ball.
                intakeUp = !intakeUp;
                if (!intakeUp) autoRaiseArmed = false;
            } else if (previousDetected && !detected) {
                // Act on color loss so a manual B raise can still hold on an empty sensor.
                intakeUp = false;
            } else if (colorConfirmed && autoRaiseArmed) {
                intakeUp = true;
                autoRaiseArmed = false;
            }
            previousDetected = detected;
            previousB = b;
        }
    }

    /** Require uninterrupted detection; every clear reading starts the wait over. */
    static final class ColorConfirmation {
        private static final double REQUIRED_SECONDS = 0.5;
        private double detectedSince = Double.NaN;

        boolean update(boolean detected, double nowSeconds) {
            if (!detected) {
                detectedSince = Double.NaN;
                return false;
            }
            if (Double.isNaN(detectedSince)) detectedSince = nowSeconds;
            return nowSeconds - detectedSince >= REQUIRED_SECONDS;
        }
    }

    private static boolean detectsColor(NormalizedRGBA colors) {
        float peak = Math.max(colors.red, Math.max(colors.green, colors.blue));
        float min = Math.min(colors.red, Math.min(colors.green, colors.blue));
        return peak >= MIN_COLOR_SIGNAL && (peak - min) / peak >= MIN_COLOR_SATURATION;
    }

    private static void configurePowerMotor(DcMotor motor, DcMotor.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private static void configureFlywheel(DcMotorEx motor, double maxRPM, double gearing, double velocityP) {
        motor.setPower(0.0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorConfigurationType type = motor.getMotorType().clone();
        type.setMaxRPM(maxRPM);
        type.setTicksPerRev(FLYWHEEL_TICKS_PER_MOTOR_REV * gearing);
        type.setGearing(gearing);
        motor.setMotorType(type);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double ratedTicksPerSecond = maxRPM * type.getTicksPerRev() / 60.0;
        motor.setVelocityPIDFCoefficients(velocityP, 0.0, 0.0, 32767.0 / ratedTicksPerSecond);
    }

    private void loadAutoState() {
        try {
            AutoTeleopState.Loaded loaded = AutoTeleopState.load();
            if (loaded != null) {
                savedAutoState = loaded.state;
                startingPose.restore(savedAutoState);
                handoffStatus = "Loaded " + loaded.file.getAbsolutePath();
            }
        } catch (IOException | SecurityException e) {
            handoffStatus = "Load failed; using defaults: " + e.getMessage();
        }
    }

    private void configurePinpoint() {
        // Read the tuned values directly so TeleOp stays aligned with autonomous.
        PinpointConfig config = Constants.localizerConfig;
        odo.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), config.offsetUnits.get());
        if (config.ticksPerUnit.get().isPresent()) {
            odo.setEncoderResolution(config.ticksPerUnit.get().getAsDouble(),
                    config.encoderResolutionUnit.get());
        } else {
            odo.setEncoderResolution(config.podType.get());
        }
        odo.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
        // Reset/calibration completes asynchronously. sampleSensors applies the
        // starting pose only after READY, then verifies it from a fresh device read.
        odo.resetPosAndIMU();
        pinpointStartupClock.reset();
        odo.update();
    }

    private void drive(double forward, double right, double rotate) {
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backLeftPower = forward - right + rotate;
        double backRightPower = forward + right - rotate;
        double maxPower = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));
        frontLeft.setPower(frontLeftPower / maxPower);
        frontRight.setPower(frontRightPower / maxPower);
        backLeft.setPower(backLeftPower / maxPower);
        backRight.setPower(backRightPower / maxPower);
    }
}
