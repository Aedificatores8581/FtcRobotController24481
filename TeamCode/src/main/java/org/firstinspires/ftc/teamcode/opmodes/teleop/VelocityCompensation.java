package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.LauncherPIDFSubsystem;

/**
 * Standalone TeleOp with RPM-scaled projectile velocity compensation,
 * Limelight targeting, Pinpoint odometry, and mecanum power normalization.
 */
@Config
@TeleOp(name = "Velocity Compensation", group = "Test")
public class VelocityCompensation extends LinearOpMode {

    // =========================================================
    // ALLIANCE & PRESETS
    // =========================================================

    public static final int ALLIANCE_RED = 1;
    public static final int ALLIANCE_BLUE = 2;
    public static int SELECTED_ALLIANCE = ALLIANCE_RED;

    public static double BallSpeedUpVel = 1950;
    public int FlowerPosition = 0;
    public double flowerpower = 0.5;
    public double flowerToggle = 0.3;

    private boolean active = false;

    private static final String[] CLUSTERS = {
            "Red Scoring",
            "Red Audience",
            "Blue Scoring",
            "Blue Audience"
    };

    private boolean clusterAllowed(int cluster) {
        if (SELECTED_ALLIANCE == ALLIANCE_RED) {
            return cluster == 0 || cluster == 1;
        }
        if (SELECTED_ALLIANCE == ALLIANCE_BLUE) {
            return cluster == 2 || cluster == 3;
        }
        return true;
    }

    private String allianceName() {
        return SELECTED_ALLIANCE == ALLIANCE_RED ? "RED" : "BLUE";
    }

    // =========================================================
    // DASHBOARD SETTINGS
    // =========================================================

    private String order(int rank, String label) {
        StringBuilder prefix = new StringBuilder();
        for (int i = 0; i < rank; i++) {
            prefix.append('\u200B'); // Zero-Width Space for telemetry ordering
        }
        return prefix.toString() + label;
    }

    public static double vel = 1880;
    public static double LAUNCH_INTAKE_SPEED = 0.7;
    public static double LAUNCH_VELOCITY_TOLERANCE = 41;
    public static double intakePower = -0.8;
    public static double transferPower = 1.0;
    public static double turnspeed = 0.8;

    public static int CORRECT_READINGS_BEFORE_SHOOT = 1;

    // Feeder / Limelight servo
    public static double position = 0.15;

    // Automatic axial positioning
    public static double AXIAL_TARGET_INCHES = 63.5;

    public static double AXIAL_P = 0.06;
    public static double AXIAL_I = 0.0;
    public static double AXIAL_D = 0.0;
    public static double AXIAL_F = 0.0;

    public static double MAX_AUTO_AXIAL = 0.30;
    public static double DRIVESMOOTHFACTOR = 0.0;

    public static double AXIAL_ERROR_TOL = 2.0;
    public static double YAW_ERROR_TOL = 2.0;

    // Automatic yaw
    public static double yawGain = 0.03;
    public static double rotationVelocityGain = 0.08;
    public static double maxAutoYaw = 0.30;

    // Velocity compensation (RPM-scaled)
    public static boolean VELOCITY_COMP_ENABLED = true;
    public static double RPM_TO_MPS_SCALE = 0.0065;
    public static double RPM_TO_MPS_OFFSET = 0.0;
    public static double MIN_BALL_SPEED_MPS = 2.0;
    public static double VELOCITY_COMP_GAIN = 1.0;
    public static double MAX_FLIGHT_TIME_SEC = 1.5;
    public static boolean AUTO_AIM_ZERO_LATERAL = false;

    // Limelight
    public static final int pythonPipeline = 3;
    public static final double maxStalenessMs = 150;

    // Ball counting thresholds (mA)
    public static double BALL_0_TO_1 = 450;
    public static double BALL_1_TO_2 = 1100;
    public static double BALL_2_TO_3 = 1700;
    public static double BALL_3_TO_4 = 2350;
    public static double BALL_HYSTERESIS = 50;
    public static double CURRENT_SMOOTHING = 0.3;

    // =========================================================
    // HARDWARE & SUBSYSTEMS
    // =========================================================

    private LauncherPIDFSubsystem launcherSubsystem;
    private VoltageSensor batteryVoltageSensor;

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

    private FtcDashboard dashboard;

    // =========================================================
    // ROBOT STATE
    // =========================================================

    private boolean intakeActive = false;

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

    // Limelight targeting & velocity compensation state
    private double rawAimYaw;
    private double rawAimAxial;
    private double aimYaw;
    private double aimAxial;
    private double compensatedBallSpeedMps;
    private double flightTimeSec;

    private double autoYaw;
    private double yawError;
    private double axialError;

    private boolean targetFound;
    private boolean aimLocked;

    private int selectedCluster = -1;

    // Axial PID state
    private double axialIntegral;
    private double previousAxialError;
    private long previousAxialTime;

    private int goodReadings = 0;

    // Ball counting state
    private int ballCount = 0;
    private double transferCurrent = 0;
    private double filteredTransferCurrent = 0;
    private boolean currentInitialized = false;

    // LEDs
    private ElapsedTime ledTimer = new ElapsedTime();
    private static final double LED_OFF = 0.000;
    private static final double LED_RED = 0.28;
    private static final double LED_ORANGE = 0.32;
    private static final double LED_YELLOW = 0.35;
    private static final double LED_GREEN = 0.500;

    // =========================================================
    // MAIN OP MODE
    // =========================================================

    @Override
    public void runOpMode() {

        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        initRobot();

        telemetry.addLine("Velocity Compensation (" + allianceName() + ") Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            updateOdometry();
            launcherAndIntake();
            drive();
            updateBallCount();
            updateLimelightHUD();
            updateLEDS();
            updateTelemetry();
        }

        launcherSubsystem.stop();
        limelight.stop();
        dashboard.stopCameraStream();
    }

    // =========================================================
    // INITIALIZATION
    // =========================================================

    private void initRobot() {

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        launcherSubsystem = new LauncherPIDFSubsystem(hardwareMap, "launcher", batteryVoltageSensor);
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
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Intake configuration
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Drive configuration
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Flower configuration
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flower.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flower.setTargetPosition(0);
        flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Pinpoint configuration
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.update();

        // Limelight & feeder configuration
        feeder.setPosition(0.04);
        limelight.pipelineSwitch(pythonPipeline);
        limelight.start();

        dashboard.startCameraStream(limelight, 10);
    }

    // =========================================================
    // LAUNCHER / MECHANISMS
    // =========================================================

    private void launcherAndIntake() {

        if (gamepad1.xWasPressed()) {
            launcherSubsystem.toggleActive();
        }

        if ((gamepad1.left_trigger >= 0.3) || AUTOLAUNCH) {
            feeder.setPosition(0.04);
        } else {
            feeder.setPosition(0.3);
        }

        launcherSubsystem.isOpen((gamepad1.left_trigger >= 0.3) || AUTOLAUNCH);
        launcherSubsystem.setTargetVelocity(vel);
        launcherSubsystem.update(gamepad2.left_bumper);

        if (gamepad1.dpad_down) {
            feeder.setPosition(Math.max(feeder.getPosition() - 0.01, 0));
        }

        if (gamepad1.dpad_up) {
            feeder.setPosition(Math.min(feeder.getPosition() + 0.01, 1));
        }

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

        flower.setPower(flowerpower);

        if (gamepad1.aWasPressed()) {
            active = !active;
        }

        FlowerPosition = active ? 185 : 0;
        flower.setTargetPosition(FlowerPosition);
        flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }

    // =========================================================
    // PINPOINT ODOMETRY
    // =========================================================

    private void updateOdometry() {
        pinpoint.update();

        forwardVelocity = pinpoint.getVelX(DistanceUnit.MM) / 1000.0;
        sidewaysVelocity = pinpoint.getVelY(DistanceUnit.MM) / 1000.0;
        angularVelocity = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    // =========================================================
    // AUTOMATIC AIM + VELOCITY COMPENSATION
    // =========================================================

    private void autoAim() {

        targetFound = false;
        aimLocked = false;
        selectedCluster = -1;

        autoYaw = 0;
        yawError = 0;
        axialError = 0;
        rawAimYaw = 0;
        rawAimAxial = 0;
        compensatedBallSpeedMps = 0;
        flightTimeSec = 0;

        axialAligned = false;
        yawAligned = false;

        double activeTarget = launcherSubsystem.getEffectiveTargetVelocity();
        launcherReady = launcherSubsystem.isReady(LAUNCH_VELOCITY_TOLERANCE);

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        double[] py = result.getPythonOutput();
        boolean fresh = result.getStaleness() < maxStalenessMs;

        if (!fresh || py == null || py.length < 7 || py[0] < 0.5) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        int cluster = (int) Math.round(py[3]);

        if (cluster < 0 || cluster >= CLUSTERS.length || !clusterAllowed(cluster)) {
            launchBlockReason = LaunchBlockReason.INCORRECT_TARGET;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        selectedCluster = cluster;
        targetFound = true;

        rawAimYaw = py[1];
        rawAimAxial = py[5] * 39.37;
        aimYaw = rawAimYaw;
        aimAxial = rawAimAxial;

        // Scale estimated ball exit speed from current launcher RPM
        double currentLauncherRpm = launcherSubsystem.getCurrentVelocity();
        compensatedBallSpeedMps = Math.max(
                MIN_BALL_SPEED_MPS,
                (currentLauncherRpm * RPM_TO_MPS_SCALE) + RPM_TO_MPS_OFFSET
        );

        // Apply velocity compensation using Pinpoint robot velocities (m/s)
        if (VELOCITY_COMP_ENABLED && rawAimAxial > 1.0 && compensatedBallSpeedMps > 0.1) {
            double rangeMeters = rawAimAxial * 0.0254;
            double rawFlightTime = rangeMeters / compensatedBallSpeedMps;
            flightTimeSec = Math.max(0.0, Math.min(MAX_FLIGHT_TIME_SEC, rawFlightTime))
                    * VELOCITY_COMP_GAIN;

            double compForwardMeters = rangeMeters - (forwardVelocity * flightTimeSec);
            double compLateralMeters = -(sidewaysVelocity * flightTimeSec);

            aimAxial = Math.max(1.0, compForwardMeters / 0.0254);
            double yawOffsetDeg = Math.toDegrees(
                    Math.atan2(compLateralMeters, Math.max(0.1, compForwardMeters))
            );
            aimYaw = rawAimYaw + yawOffsetDeg;
        }

        // Automatic yaw command
        yawError = aimYaw;
        autoYaw = -yawError * yawGain - angularVelocity * rotationVelocityGain;
        autoYaw = Math.max(-maxAutoYaw, Math.min(maxAutoYaw, autoYaw));

        // Auto aim disabled for driving: still report target & alignment telemetry
        if (gamepad1.right_trigger < 0.3) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            goodReadings = 0;
            AUTOLAUNCH = false;
            return;
        }

        // Axial PID
        axialError = -(AXIAL_TARGET_INCHES - aimAxial);

        long currentTime = System.nanoTime();
        double dt = previousAxialTime == 0
                ? 0
                : (currentTime - previousAxialTime) / 1e9;

        if (dt > 0 && dt < 0.1) {
            axialIntegral += axialError * dt;
        }

        double axialDerivative = dt > 0
                ? (axialError - previousAxialError) / dt
                : 0;

        axial = AXIAL_P * axialError
                + AXIAL_I * axialIntegral
                + AXIAL_D * axialDerivative
                + AXIAL_F;

        axial = Math.max(-MAX_AUTO_AXIAL, Math.min(MAX_AUTO_AXIAL, axial));

        previousAxialError = axialError;
        previousAxialTime = currentTime;

        if (AUTO_AIM_ZERO_LATERAL) {
            lateral = 0.0;
        }
        yaw = -autoYaw;

        // Alignment checks
        axialAligned = Math.abs(axialError) <= AXIAL_ERROR_TOL;
        yawAligned = Math.abs(yawError) <= YAW_ERROR_TOL;

        if (!yawAligned) {
            launchBlockReason = LaunchBlockReason.YAW_NOT_ALIGNED;
            goodReadings = 0;
        } else if (!axialAligned) {
            launchBlockReason = LaunchBlockReason.AXIAL_NOT_ALIGNED;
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

        // 1. Base manual drive inputs
        axial = -gamepad1.left_stick_y;
        lateral = gamepad1.left_stick_x;
        yaw = gamepad1.right_stick_x * turnspeed;

        // 2. Apply auto-aim overrides when trigger is held
        autoAim();

        // 3. Mecanum kinematics
        frontLeftPower = axial + lateral + yaw;
        frontRightPower = axial - lateral - yaw;
        backLeftPower = axial - lateral + yaw;
        backRightPower = axial + lateral - yaw;

        // 4. Optional smoothing relative to previous motor power
        frontLeftPower = frontLeftPower - (FL.getPower() * -DRIVESMOOTHFACTOR);
        frontRightPower = frontRightPower - (FR.getPower() * -DRIVESMOOTHFACTOR);
        backLeftPower = backLeftPower - (BL.getPower() * -DRIVESMOOTHFACTOR);
        backRightPower = backRightPower - (BR.getPower() * -DRIVESMOOTHFACTOR);

        // 5. Normalize motor powers so no motor exceeds [-1.0, 1.0]
        double maxPower = Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        );

        if (maxPower > 1.0) {
            frontLeftPower /= maxPower;
            frontRightPower /= maxPower;
            backLeftPower /= maxPower;
            backRightPower /= maxPower;
        }

        // 6. Send powers to drive motors
        FL.setPower(frontLeftPower);
        FR.setPower(frontRightPower);
        BL.setPower(backLeftPower);
        BR.setPower(backRightPower);

        // 7. Limelight servo positioning
        limelightServo.setPosition(position);
    }

    // =========================================================
    // BALL COUNTING
    // =========================================================

    private void updateBallCount() {

        if (transfer.getPower() <= 0.05) {
            return;
        }

        transferCurrent = transfer.getCurrent(CurrentUnit.MILLIAMPS);

        if (!currentInitialized) {
            filteredTransferCurrent = transferCurrent;
            currentInitialized = true;
        } else {
            filteredTransferCurrent =
                    CURRENT_SMOOTHING * transferCurrent
                            + (1 - CURRENT_SMOOTHING) * filteredTransferCurrent;
        }

        double[] increaseThresholds = {
                BALL_0_TO_1,
                BALL_1_TO_2,
                BALL_2_TO_3,
                BALL_3_TO_4
        };

        while (ballCount < 4 &&
                filteredTransferCurrent >= increaseThresholds[ballCount]) {
            ballCount++;
        }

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

        double headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);

        int flags = 4;
        if (gamepad1.right_trigger >= 0.5) {
            flags |= 1;
        }
        if (aimLocked) {
            flags |= 2;
        }

        limelight.updatePythonInputs(new double[]{
                headingDeg,
                launcherSubsystem.getCurrentVelocity(),
                launcherSubsystem.getEffectiveTargetVelocity(),
                Math.toDegrees(angularVelocity),
                flags,
                forwardVelocity,
                sidewaysVelocity,
                SELECTED_ALLIANCE,
                Math.min(4, Math.max(0, ballCount))
        });
    }

    // =========================================================
    // LED SYSTEM
    // =========================================================

    private void updateLEDS() {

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
        }
    }

    // =========================================================
    // TELEMETRY
    // =========================================================

    private void updateTelemetry() {
        double currentLauncherVel = launcherSubsystem.getCurrentVelocity();
        double effectiveTargetVel = launcherSubsystem.getEffectiveTargetVelocity();

        telemetry.addLine(order(0, "========== TARGETING =========="));
        telemetry.addData(order(1, "Alliance"), allianceName());
        telemetry.addData(order(2, "Target"), targetFound ? CLUSTERS[selectedCluster] : "NO TARGET");
        telemetry.addData(order(3, "Launch Status"), launchBlockReason);
        telemetry.addData(order(4, "Aim Locked"), aimLocked ? "YES" : "NO");
        telemetry.addData(order(5, "Yaw Error"), "%.2f / %.2f deg", yawError, YAW_ERROR_TOL);
        telemetry.addData(order(6, "Distance Error"), "%.2f / %.2f in", axialError, AXIAL_ERROR_TOL);
        telemetry.addData(order(7, "Comp / Raw Dist"), "%.2f / %.2f in", aimAxial, rawAimAxial);
        telemetry.addData(order(8, "Comp / Raw Yaw"), "%.2f / %.2f deg", aimYaw, rawAimYaw);
        telemetry.addData(order(9, "Flight Time / Speed"), "%.3fs / %.2f m/s", flightTimeSec, compensatedBallSpeedMps);
        telemetry.addData(order(10, "Launcher Velocity"), "%.0f / %.0f RPM", currentLauncherVel, effectiveTargetVel);
        telemetry.addData(order(11, "Launcher Ready"), launcherReady ? "YES" : "NO");
        telemetry.addData(order(12, "Yaw Aligned"), yawAligned ? "YES" : "NO");
        telemetry.addData(order(13, "Distance Aligned"), axialAligned ? "YES" : "NO");
        telemetry.addData("Good readings", goodReadings);
        telemetry.addData("Ball count", ballCount);
        telemetry.addData("Transfer current (mA)", filteredTransferCurrent);
        telemetry.update();
    }
}