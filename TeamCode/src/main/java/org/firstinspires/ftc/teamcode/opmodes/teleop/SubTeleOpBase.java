package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


/**
 * Shared TeleOp base class for Red and Blue alliances.
 * <p>
 * Handles:
 * - Mecanum drive
 * - Limelight Python SnapScript targeting
 * - Automatic aiming and distance control
 * - Launcher (Custom Voltage-Compensated PIDFS + Bang-Bang), feeder, and intake
 * - Pinpoint odometry
 * - Limelight HUD communication
 * <p>
 * Run MainTeleOpRed or MainTeleOpBlue.
 */
@Config
public abstract class SubTeleOpBase extends LinearOpMode {

    // =========================================================
    // ALLIANCE
    // =========================================================

    protected static final int ALLIANCE_RED = 1;
    protected static final int ALLIANCE_BLUE = 2;
    private int loopsSinceTarget;
    private static int MAX_LOOPS_SINCE_TARGET = 30;
    private static double FALLBACK_LAUNCHER_VELOCITY = 1880;

    protected abstract int getAlliance();

    private static final String[] CLUSTERS = {
            "Red Scoring",
            "Red Audience",
            "Blue Scoring",
            "Blue Audience"
    };

    private boolean clusterAllowed(int cluster) {
        if (getAlliance() == ALLIANCE_RED) {
            return cluster == 0 || cluster == 1;
        }

        if (getAlliance() == ALLIANCE_BLUE) {
            return cluster == 2 || cluster == 3;
        }

        return true;
    }

    private String allianceName() {
        return getAlliance() == ALLIANCE_RED ? "RED" : "BLUE";
    }


    // =========================================================
    // DASHBOARD SETTINGS
    // =========================================================

    // Launcher Custom PIDFS + Bang-Bang Gains
    private static double kS = 0.35; // Volts to overcome static friction
    private static double kV = 0.00465; // Volts per tick/sec
    private static double kP = 0.0064; // Proportional recovery gain (Volts per tick/sec error)
    private static double BANG_BANG_THRESHOLD = 250.0; // Ticks/sec error threshold for 100% spin-up power

    private static double B = 1050;
    private static double M = 13;
    private static double vel = 1880;
    private static double LAUNCH_INTAKE_SPEED = 0.7;
    private static double LAUNCH_VELOCITY_TOLERANCE = 41;
    private static double intakePower = -0.8;
    private static double transferPower = 0.7;
    private static double turnspeed = 0.8;

    private static int CORRECT_READINGS_BEFORE_SHOOT = 1;

    // Feeder / Limelight servo
    private static double position = 0.15;

    private static double MAX_BRAKE_POWER = 0.25; // Max reverse power to slow down (0.0 to 0.5)


    // Automatic axial positioning
    private static double AXIAL_TARGET_INCHES = 63.5;
    private static double DRIVESMOOTHFACTOR = 0.0;
    private static double YAW_ERROR_TOL = 2.5;

    // Automatic yaw
    private static double yawGain = 0.03;
    private static double rotationVelocityGain = 0.08;
    private static double maxAutoYaw = 0.30;

    // Limelight
    private static final int pythonPipeline = 3;
    private static final double maxStalenessMs = 150;


    // =========================================================
    // HARDWARE
    // =========================================================

    private DcMotorEx launcher;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx flower;

    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;

    private Servo feeder;
    private Servo limelightServo;
    private Servo lightRight;
    private Servo lightLeft;

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor batteryVoltageSensor;

    private FtcDashboard dashboard;


    // =========================================================
    // ROBOT STATE
    // =========================================================

    private boolean launcherActive = true;
    private boolean intakeActive = false;

    // Launch diagnostics
    private enum LaunchBlockReason {
        READY("READY"),
        AUTO_AIM_OFF("AUTO AIM OFF"),
        NO_TARGET_DETECTED("NO TARGET DETECTED"),
        YAW_NOT_ALIGNED("YAW NOT ALIGNED"),
        AXIAL_NOT_ALIGNED("AXIAL NOT ALIGNED"),
        LAUNCHER_SPINNING_UP("LAUNCHER SPINNING UP"),
        INCORRECT_TARGET("INCORRECT TARGET");

        public final String label;

        LaunchBlockReason(String label) {
            this.label = label;
        }

        @Override
        public String toString() {
            return label;
        }
    }

    private LaunchBlockReason launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;

    private boolean launcherReady;
    private boolean axialAligned;
    private boolean yawAligned;
    private boolean AUTOLAUNCH = false;

    // Drive commands
    private double axial;
    private double lateral;
    private double yaw;

    // Drive motor powers
    private double frontLeftPower;
    private double frontRightPower;
    private double backLeftPower;
    private double backRightPower;

    // Pinpoint velocity
    private double forwardVelocity;
    private double sidewaysVelocity;
    private double angularVelocity;

    // Limelight targeting
    private double aimYaw;
    private double aimAxial;

    private double autoYaw;
    private double yawError;
    private double axialError;

    private boolean targetFound;
    private boolean aimLocked;

    private int selectedCluster = -1;

    public double flowerToggle = 0.3;

    private int goodReadings = 0;

    private final ElapsedTime blinkTimer = new ElapsedTime();


    // =========================================================
    // MAIN OP MODE
    // =========================================================

    @Override
    public void runOpMode() {

        dashboard = FtcDashboard.getInstance();

        telemetry = new MultipleTelemetry(
                telemetry,
                dashboard.getTelemetry()
        );
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        initRobot();
        afterInit();

        telemetry.addLine("Limelight Aim " + allianceName() + " Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Update robot localization and velocity.
            updateOdometry();
            // Handle launcher, feeder, and intake.
            launcherAndIntake();
            // Calculate automatic and manual drive (includes auto aiming).
            drive();
            // Ball count
            updateBallCount();
            // Send robot information to the Limelight HUD.
            updateLimelightHUD();
            // Update LEDs
            updateLEDS();
            // Display robot information and Dashboard graphs.
            updateTelemetry();
        }

        limelight.stop();
        dashboard.stopCameraStream();
    }


    // =========================================================
    // INITIALIZATION
    // =========================================================

    private void initRobot() {

        // Enable AUTO bulk caching on all hubs for high-speed loop times
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Hardware mapping
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        flower = hardwareMap.get(DcMotorEx.class, "flower");

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        feeder = hardwareMap.get(Servo.class, "feeder");
        limelightServo = hardwareMap.get(Servo.class, "limelightservo");

        lightLeft = hardwareMap.get(Servo.class, "lightLeft");
        lightRight = hardwareMap.get(Servo.class, "lightRight");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );


        // -------------------------
        // Launcher configuration
        // -------------------------

        launcher.setDirection(DcMotor.Direction.REVERSE);

        // Bypass slow internal REV PIDF for instant voltage control
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // FLOAT (Coast) prevents energy loss and jerky deceleration when dropping RPM
        launcher.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );


        // -------------------------
        // Intake configuration
        // -------------------------

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
// -------------------------
// Drive configuration
// -------------------------
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
// -------------------------
// Pinpoint configuration
// -------------------------
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.update();
// -------------------------
// Limelight configuration
// -------------------------
        feeder.setPosition(0.04);
        limelight.pipelineSwitch(pythonPipeline);
        limelight.start();
        dashboard.startCameraStream(limelight, 10);
    }

    // =========================================================
// LAUNCHER / MECHANISMS
// =========================================================
    private void launcherAndIntake() {
// Calculate target launcher velocity
        if (loopsSinceTarget > MAX_LOOPS_SINCE_TARGET) {
            vel = FALLBACK_LAUNCHER_VELOCITY;
        } else if (targetFound) {
            vel = LINEARFUNCTION(M, aimAxial, B);
        }
// X = Toggle launcher
        if (gamepad1.xWasPressed()) {
            launcherActive = !launcherActive;
        }
        double targetVel = launcherActive ? vel : 0.0;
// Custom Fast PIDFS + Bang-Bang Controller
        if (gamepad2.left_bumper) {
// Manual reverse override
            launcher.setPower(-1.0);
        } else if (targetVel <= 0) {
// Coast down naturally when off or dropping speed
            launcher.setPower(0.0);
        } else {
            double currentVel = launcher.getVelocity();
            double error = targetVel - currentVel;
            if (error > BANG_BANG_THRESHOLD) {
// Full 100% power for rapid spin-up
                launcher.setPower(1.0);
            } else {
// Voltage-compensated Feedforward + Proportional feedback
                double ffVolts = (kS * Math.signum(targetVel)) + (kV * targetVel);
                double fbVolts = kP * error;
                double voltage = batteryVoltageSensor.getVoltage();
                double power = (ffVolts + fbVolts) / voltage;

// Allow controlled reverse power to decelerate quickly for closer shots
                launcher.setPower(Range.clip(power, -MAX_BRAKE_POWER, 1.0));

            }
        }
// -------------------------
// Feeder control
// Left trigger = Retract feeder
// Otherwise = Extend feeder
// -------------------------
        if ((gamepad1.left_trigger >= 0.3) || (AUTOLAUNCH)) {
            feeder.setPosition(0.04);
        } else {
            feeder.setPosition(0.3);
        }
// -------------------------
// Intake toggle
// Right bumper = Toggle intake
// -------------------------
        if (gamepad1.rightBumperWasPressed()) {
            intakeActive = !intakeActive;
        }
        if (intakeActive) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }
        if (gamepad1.left_bumper || gamepad2.right_trigger >= 0.7 || (ballCount == 4)) {
            intake.setPower(-intakePower);
        }
        if (gamepad2.a) {
            flower.setPower(flowerToggle);
        } else if (gamepad2.b) {
            flower.setPower(-flowerToggle);
        } else {
            flower.setPower(0);
        }
    }

    // =========================================================
// PINPOINT ODOMETRY
// =========================================================
    private void updateOdometry() {
        pinpoint.update();
        forwardVelocity =
                pinpoint.getVelX(DistanceUnit.MM) / 1000.0;
        sidewaysVelocity =
                pinpoint.getVelY(DistanceUnit.MM) / 1000.0;
        angularVelocity =
                pinpoint.getHeadingVelocity(
                        UnnormalizedAngleUnit.RADIANS
                );
    }

    // =========================================================
// AUTOMATIC AIM
// =========================================================
    private void autoAim() {
        targetFound = false;
        aimLocked = false;
        selectedCluster = -1;
        autoYaw = 0;
        yawError = 0;
        yawAligned = false;
        double activeTarget = launcherActive ? vel : 0.0;
        launcherReady = launcherActive &&
                (Math.abs(launcher.getVelocity() - activeTarget) <= LAUNCH_VELOCITY_TOLERANCE);
// Read Limelight
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            aimYaw = 0;
            aimAxial = 0;
            loopsSinceTarget += 1;
            return;
        }
        double[] py = result.getPythonOutput();
        boolean fresh =
                result.getStaleness() < maxStalenessMs;
        if (!fresh) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            loopsSinceTarget += 1;
            return;
        }
        if (py == null || py.length < 7) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            loopsSinceTarget += 1;
            return;
        }
        if (py[0] < 0.5) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            loopsSinceTarget += 1;
            return;
        }
// Validate cluster
        int cluster = (int) Math.round(py[3]);
        if (cluster < 0 ||
                cluster >= CLUSTERS.length ||
                !clusterAllowed(cluster)) {
            launchBlockReason = LaunchBlockReason.INCORRECT_TARGET;
            aimYaw = 0;
            aimAxial = 0;
            loopsSinceTarget += 1;
            return;
        }
        loopsSinceTarget = 0;
        selectedCluster = cluster;
        targetFound = true;
        aimYaw = py[1];
        aimAxial = py[5] * 39.37;
// Automatic yaw
        yawError = aimYaw;
        autoYaw =
                -yawError * yawGain
                        - angularVelocity * rotationVelocityGain;
        autoYaw = Math.max(
                -maxAutoYaw,
                Math.min(maxAutoYaw, autoYaw)
        );
// Auto aim disabled: still report target information.
        if (gamepad1.right_trigger < 0.5) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            goodReadings = 0;
            AUTOLAUNCH = false;
            return;
        }
// Override manual yaw
        yaw = -autoYaw;
        if (gamepad1.right_trigger >= 0.3) {
            frontLeftPower = axial + lateral + yaw;
            frontRightPower = axial - lateral - yaw;
            backLeftPower = axial - lateral + yaw;
            backRightPower = axial + lateral - yaw;
        }
        yawAligned =
                Math.abs(yawError) <= YAW_ERROR_TOL;
// Determine why the robot cannot launch.
        if (!yawAligned) {
            launchBlockReason = LaunchBlockReason.YAW_NOT_ALIGNED;
            goodReadings = 0;
        } else if (!launcherReady) {
            launchBlockReason = LaunchBlockReason.LAUNCHER_SPINNING_UP;
            goodReadings = Math.max(0, goodReadings - 1);
            axial = 0;
            yaw = 0;
        } else {
            launchBlockReason = LaunchBlockReason.READY;
            aimLocked = true;
            goodReadings += 1;
            if (goodReadings >= CORRECT_READINGS_BEFORE_SHOOT) {
                AUTOLAUNCH = true;
            }
            axial = 0;
            yaw = 0;
        }
    }

    // =========================================================
// DRIVE
// =========================================================
    private void drive() {
// -------------------------
// Manual drive input
// -------------------------
        axial = -gamepad1.left_stick_y;
        lateral = gamepad1.left_stick_x;
        yaw = gamepad1.right_stick_x;
        frontLeftPower = axial + lateral + (turnspeed * yaw);
        frontRightPower = axial - lateral - (turnspeed * yaw);
        backLeftPower = axial - lateral + (turnspeed * yaw);
        backRightPower = axial + lateral - (turnspeed * yaw);
        frontLeftPower = (frontLeftPower - FL.getPower() * -DRIVESMOOTHFACTOR);
        frontRightPower = (frontRightPower - FR.getPower() * -DRIVESMOOTHFACTOR);
        backLeftPower = (backLeftPower - BL.getPower() * -DRIVESMOOTHFACTOR);
        backRightPower = (backRightPower - BR.getPower() * -DRIVESMOOTHFACTOR);
// -------------------------
// Automatic aiming
// -------------------------
        autoAim();
// Drive assist hook. Returns null in the normal TeleOps, so they behave as before.
        double[] assisted = modifyDrive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                turnspeed * gamepad1.right_stick_x,
                targetFound && gamepad1.right_trigger >= 0.5,
                -autoYaw
        );
        if (assisted != null) {
            frontLeftPower = assisted[0];
            frontRightPower = assisted[1];
            backLeftPower = assisted[2];
            backRightPower = assisted[3];
        }
// -------------------------
// Send motor powers
// -------------------------
        FL.setPower(frontLeftPower);
        FR.setPower(frontRightPower);
        BL.setPower(backLeftPower);
        BR.setPower(backRightPower);
// -------------------------
// Limelight servo positioning
// -------------------------
        limelightServo.setPosition(position);
    }

    // =========================================================
// BALL COUNTING
// =========================================================
    private static double BALL_0_TO_1 = 450;
    private static double BALL_1_TO_2 = 1100;
    private static double BALL_2_TO_3 = 1700;
    private static double BALL_3_TO_4 = 2150;
    // Lower thresholds prevent count fluctuations
    private static double BALL_HYSTERESIS = 50;
    // Current smoothing
    private static double CURRENT_SMOOTHING = 0.3;
    private int ballCount = 0;
    private double transferCurrent = 0;
    private double filteredTransferCurrent = 0;
    private boolean currentInitialized = false;

    private void updateBallCount() {
// Don't update the count when the transfer is stopped.
        if (transfer.getPower() <= 0.05) {
            return;
        }
// Read transfer motor current in milliamps.
        transferCurrent = transfer.getCurrent(CurrentUnit.MILLIAMPS);
// Smooth current readings.
        if (!currentInitialized) {
            filteredTransferCurrent = transferCurrent;
            currentInitialized = true;
        } else {
            filteredTransferCurrent =
                    CURRENT_SMOOTHING * transferCurrent
                            + (1 - CURRENT_SMOOTHING) * filteredTransferCurrent;
        }
// Increasing ball count thresholds.
        double[] increaseThresholds = {
                BALL_0_TO_1,
                BALL_1_TO_2,
                BALL_2_TO_3,
                BALL_3_TO_4
        };
// Allow multiple count changes if current jumps significantly.
        while (ballCount < 4 &&
                filteredTransferCurrent >= increaseThresholds[ballCount]) {
            ballCount++;
        }
// Decreasing ball count thresholds.
        while (ballCount > 0 &&
                filteredTransferCurrent <
                        increaseThresholds[ballCount - 1] - BALL_HYSTERESIS) {
            ballCount--;
        }
    }

    // =========================================================
// LIMELIGHT HUD COMMUNICATION
// =========================================================
    private void updateLimelightHUD() {
        double headingDeg =
                pinpoint.getHeading(AngleUnit.DEGREES);
// Bit flags:
// 1 = Auto aim active
// 2 = Target locked
// 4 = Robot connected
        int flags = 4;
        if (gamepad1.right_trigger >= 0.5) {
            flags |= 1;
        }
        if (aimLocked) {
            flags |= 2;
        }
        limelight.updatePythonInputs(new double[]{
                headingDeg,                              // [0] Heading
                launcher.getVelocity(),                  // [1] Launcher velocity
                vel,                                     // [2] Launcher target
                Math.toDegrees(angularVelocity),         // [3] Yaw velocity
                flags,                                   // [4] Status flags
                forwardVelocity,                         // [5] Forward velocity
                sidewaysVelocity,                        // [6] Sideways velocity
                getAlliance(),                           // [7] Alliance
                Math.min(4, Math.max(0, ballCount))      // [8] Ball count
        });
    }

    // =========================================================
// LED SYSTEM
// =========================================================
    private final ElapsedTime ledTimer = new ElapsedTime();
    // LED colors (goBILDA servo positions)
    private static final double LED_OFF = 0.000;
    private static final double LED_RED = 0.28;
    private static final double LED_ORANGE = 0.32;
    private static final double LED_YELLOW = 0.35;
    private static final double LED_GREEN = 0.500;
    private static final double LED_CYAN = 0.555;
    private static final double LED_BLUE = 0.611;
    private static final double LED_VIOLET = 0.722;
    private static final double LED_WHITE = 1.000;

    private double blendColor(double a, double b, double amount) {
        amount = Math.max(0, Math.min(1, amount));
        return a + (b - a) * amount;
    }

    private void updateLEDS() {
        double time = ledTimer.seconds();
        if (ballCount == 0) {
            lightRight.setPosition(LED_OFF);
            lightLeft.setPosition(LED_OFF);
        } else if (ballCount == 1) {
            lightRight.setPosition(LED_RED);
            lightLeft.setPosition(LED_RED);
        } else if (ballCount == 2) {
            lightRight.setPosition(LED_ORANGE);
            lightLeft.setPosition(LED_ORANGE);
        } else if (ballCount == 3) {
            lightRight.setPosition(LED_YELLOW);
            lightLeft.setPosition(LED_YELLOW);
        } else if (ballCount == 4) {
            lightRight.setPosition(LED_GREEN);
            lightLeft.setPosition(LED_GREEN);
            intake.setPower(-intakePower);
        }
    }

    // =========================================================
// TELEMETRY & DASHBOARD GRAPHING
// =========================================================
    private String buildVelocityBar(double actual, double target, int width) {
        double scaleMax = Math.max(2500.0, Math.max(actual, target) * 1.15);
        scaleMax = Math.max(1.0, scaleMax);
        int actualPosition = (int) Math.round(
                Math.max(0.0, Math.min(1.0, actual / scaleMax)) * width
        );
        int targetPosition = (int) Math.round(
                Math.max(0.0, Math.min(1.0, target / scaleMax)) * width
        );
        StringBuilder bar = new StringBuilder("[");
        for (int i = 0; i < width; i++) {
            if (i == targetPosition && i == actualPosition) {
                bar.append("X");
            } else if (i == targetPosition) {
                bar.append("|");
            } else if (i < actualPosition) {
                bar.append("#");
            } else {
                bar.append(".");
            }
        }
        bar.append("]");
        return bar.toString();
    }

    private String buildBallBar(int count) {
        int safeCount = Math.max(0, Math.min(4, count));
        StringBuilder bar = new StringBuilder("[");
        for (int i = 0; i < 4; i++) {
            bar.append(i < safeCount ? "#" : "-");
        }
        bar.append("] ").append(safeCount).append("/4");
        return bar.toString();
    }

    private String statusHtml(boolean active) {
        return active
                ? "● OK"
                : "○ --";
    }

    private String sectionHtml(String name) {
        return "━━ " + name + " ━━";
    }

    private void updateTelemetry() {
        double actualVelocity = launcher.getVelocity();
        double activeTarget = launcherActive ? vel : 0.0;
        double velocityError = Math.abs(actualVelocity - activeTarget);
// Send numeric data to FTC Dashboard for live velocity graphing
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Launcher Target Vel", activeTarget);
        packet.put("Launcher Actual Vel", actualVelocity);
        packet.put("Launcher Error", activeTarget - actualVelocity);
        packet.put("Launcher Power", launcher.getPower());
        dashboard.sendTelemetryPacket(packet);
        double intakeMilliAmps = intake.getCurrent(CurrentUnit.MILLIAMPS);
        double transferMilliAmps = transfer.getCurrent(CurrentUnit.MILLIAMPS);
        double flowerMilliAmps = flower.getCurrent(CurrentUnit.MILLIAMPS);
        telemetry.addLine("╔══════════════════════════════╗");
        telemetry.addLine("║       ROBOT TELEMETRY        ║");
        telemetry.addLine("╚══════════════════════════════╝");
        telemetry.addLine(sectionHtml("LAUNCHER"));
        telemetry.addLine(
                "Velocity: "
                        + String.format("%.0f / %.0f ticks/s", actualVelocity, activeTarget)
        );
        telemetry.addLine("Speed: "
                + buildVelocityBar(actualVelocity, activeTarget, 24));
        telemetry.addLine("Error: "
                + String.format("%.0f ticks/s", velocityError));
        telemetry.addLine("Ready: "
                + statusHtml(launcherReady));
        telemetry.addLine(sectionHtml("TARGETING"));
        String targetName = targetFound && selectedCluster >= 0
                ? CLUSTERS[selectedCluster] : "NO TARGET";
        String targetColor = targetFound ? "#55DD88" : "#FF6B6B";
        telemetry.addLine("Target: " + targetName);
        telemetry.addLine("Launch: "
                + launchBlockReason);
        telemetry.addLine("Aim locked: "
                + statusHtml(aimLocked));
        telemetry.addLine("Yaw error: "
                + String.format("%.2f deg (limit %.2f)", yawError, YAW_ERROR_TOL));
        telemetry.addLine("Axial distance: "
                + String.format("%.1f in (target %.1f)", aimAxial, AXIAL_TARGET_INCHES));
        telemetry.addLine("Yaw aligned: "
                + statusHtml(yawAligned));
        telemetry.addLine("Distance aligned: "
                + statusHtml(axialAligned));
        telemetry.addLine("Good readings: "
                + goodReadings);
        telemetry.addLine(sectionHtml("GAME PIECES"));
        telemetry.addLine("Ball count: "
                + buildBallBar(ballCount));
        telemetry.addLine(sectionHtml("MECHANISMS"));
        telemetry.addLine("Intake: "
                + statusHtml(intakeActive)
                + String.format(" %.0f mA", intakeMilliAmps));
        telemetry.addLine(String.format(
                "Transfer: %.0f mA", transferMilliAmps));
        telemetry.addLine(String.format(
                "Flower: %.0f mA", flowerMilliAmps));
        addExtraTelemetry();
        telemetry.update();
    }
// =========================================================
// HOOKS  (overridden by SubDriveAssist)
// =========================================================

    /**
     * Runs once during init, after the hardware is set up.
     */
    protected void afterInit() {
    }

    /**
     * Change the drive output. Sticks: axial forward +, lateral right +, yaw clockwise +.
     * Return {FL, FR, BL, BR}, or null to keep the powers already calculated.
     */
    protected double[] modifyDrive(double stickAxial, double stickLateral, double stickYaw,
                                   boolean aiming, double aimYawPower) {
        return null;
    }

    protected void addExtraTelemetry() {
    }

    private double LINEARFUNCTION(double m, double x, double b) {
        return m * x + b;
    }
}