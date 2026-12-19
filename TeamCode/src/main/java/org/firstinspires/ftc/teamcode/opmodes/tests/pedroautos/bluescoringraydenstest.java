package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.util.List;
import java.util.Locale;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "Blue Scoring Raydens Test", group = "autotest")
public class bluescoringraydenstest extends LinearOpMode {

    // Tag ID range for Blue Scoring hive tip check.
    private static final int MIN_TAG_ID = RobotConstants.TAG_BLUE_SCORING_MIN;
    private static final int MAX_TAG_ID = RobotConstants.TAG_BLUE_SCORING_MAX;

    private static final int TOTAL_PATHS = 8;
    // If fewer than this many seconds remain in auto, skip shooting and switch to max speed.
    private static final double RUSH_TIME_REMAINING_SECONDS = 6.0;

    // Stuck skip (non-final path steps only): if the robot moves less than STUCK_DISTANCE_IN inches
    // (and turns less than STUCK_TURN_DEG) for STUCK_TIME_SEC, give up on that path and go to the next step.
    // Shooting / scanning / turn-to-face / final park steps never use this.
    private static final double STUCK_DISTANCE_IN = 1.0;
    private static final double STUCK_TIME_SEC = 1.5;
    private static final double STUCK_TURN_DEG = 10.0;

    // Anti-drift while shooting: stops Pedro hold() (which uses FLOAT) and pushes opposite
    // any detected drift away from where the robot stopped to shoot.
    private static final double SHOOT_DRIFT_DEADBAND_IN = 0.5;
    private static final double SHOOT_DRIFT_HEADING_DEADBAND_DEG = 2.0;
    private static final double SHOOT_DRIFT_KP = 0.12;        // drive power per inch of drift
    private static final double SHOOT_DRIFT_TURN_KP = 0.5;    // turn power per radian of heading drift
    private static final double SHOOT_DRIFT_MAX_POWER = 0.35; // cap so it never jerks while shooting

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Top wall (y ~ 133, scoring side) facing -Y (-90 deg) toward the HIVE.
    private final Pose start = poseFactory.of(83.5947, 132.8751, -90);
    private final Pose path1 = poseFactory.of(83.5709, 129.7119, -90.4309);
    private final Pose point2 = poseFactory.of(123.261, 132.2261, 3.6247);
    private final Pose point3 = poseFactory.of(83.9686, 132.3989, 179.748);
    private final Pose point4 = poseFactory.of(83.7987, 129.4661, 86.6854);
    private final Pose point5 = poseFactory.of(127.9338, 102.048, -31.8498);
    private final Pose point6 = poseFactory.of(83.9092, 132.6964, -34.8443);
    private final Pose point7 = poseFactory.of(84.0869, 129.425, -86.8921);
    private final Pose point8 = poseFactory.of(131.2453, 47.2067, 89.5322);
    private final Pose point8Control1 = poseFactory.of(131.5976, 90.356, 0);

    // ---- Standalone mini PedroAutoBase state ----
    private Follower follower;
    private Launcher launcher;
    private Intake intake;
    private Vision vision;
    private DcMotorEx flower;

    private int stepCounter = 0;
    private int pathsCompleted = 0;
    private String stepName = "Init";
    private int stuckSkips = 0;
    private String stuckStepsLog = "none";
    private boolean flowerDown = false;
    private boolean isShooting = false;
    private boolean rushMode = false;

    // Saved Foresight speed settings so rush mode does not permanently alter Constants.foresightConfig.
    private Double savedMaxPathSpeed;
    private Double savedMaxVelocityConstraint;
    private Double savedMaxAccelerationConstraint;
    private Double savedMaxBrakingPower;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    // ---- Autonomous routine ----
    public Command autoRoutine() {
        return sequential(
                // Shot #1 (before Path 1): scan + spin up, fire preloaded balls, keep flywheel spinning
                scanAndShootIfTimeCommand(MIN_TAG_ID, MAX_TAG_ID, LauncherConfig.SCAN_TIME, true),

                // Path 1: turn on intake, then run Paths 1 through 4
                intakeOnCommand(),
                followStep(1, "Path 1 (Intake On)", path1()),
                followStep(2, "Path 2", path2()),
                followStep(3, "Path 3", path3()),
                followStep(4, "Path 4", path4()),

                // Shot #2 (after Path 4): align heading and fire immediately (flywheel stayed on; skips if < 6s left)
                faceHeadingIfTimeCommand(start.heading()),
                shootImmediatelyIfTimeCommand(true),

                // Path 5: turn on flower (lower flower + intake on), then run Paths 5 through 7
                flowerDownCommand(true),
                followStep(5, "Path 5 (Flower Down)", path5()),
                followStep(6, "Path 6", path6()),
                followStep(7, "Path 7", path7()),

                // Shot #3 (after Path 7): align heading and fire immediately, then stop flywheel (skips if < 6s left)
                faceHeadingIfTimeCommand(start.heading()),
                shootImmediatelyIfTimeCommand(false),

                // Path 8: raise flower, turn off intake, and drive to final park (never stuck-skip final park)
                flowerDownCommand(false),
                followParkStep(8, "Path 8 (Flower Up + Intake Off)", path8())
        );
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        flower = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.FLOWER_MOTOR);
        if (flower != null) {
            flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            flower.setPower(LauncherConfig.FLOWER_HOLD_POWER);
        }

        launcher = new Launcher(hardwareMap, telemetry);
        launcher.init();

        intake = new Intake(hardwareMap, telemetry);
        intake.init();

        vision = new Vision(hardwareMap, telemetry);
        vision.init();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            throw new IllegalStateException("Constants.create(hardwareMap) returned null");
        }
        saveForesightSpeedSettings();
        follower.setPose(start);
        follower.update();

        try {
            while (opModeInInit()) {
                updateSubsystems();

                telemetry.addData("Status", "INIT done. Keep the robot still.");
                Pose pose = follower.pose();
                if (pose != null) {
                    telemetry.addData("Pose", "x: %.1f, y: %.1f, heading: %.1f deg",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                }
                telemetry.update();
            }

            matchTimer.reset();
            stepTimer.reset();

            if (opModeIsActive()) {
                setFlowerDown(false);
                stepCounter = 0;
                pathsCompleted = 0;
                rushMode = false;
                stepName = "Running";

                Command routine = autoRoutine();
                if (RobotConstants.AUTO_START_DELAY_SECONDS > 0) {
                    routine = sequential(
                            instant(() -> {
                                stepName = "Start delay";
                                stepTimer.reset();
                            }),
                            waitMs(RobotConstants.AUTO_START_DELAY_SECONDS * 1000.0),
                            routine
                    );
                }
                schedule(routine);

                while (opModeIsActive()) {
                    // Watch the auto clock: under 6 seconds left, switch to max speed immediately.
                    if (!rushMode && isLowTime()) {
                        enableMaxSpeed();
                    }

                    updateSubsystems();
                    Scheduler.execute();

                    telemetry.addData("Paths completed", "%d / %d", pathsCompleted, TOTAL_PATHS);
                    telemetry.addData("Current step", "%d: %s (%.1f s)", stepCounter, stepName, stepTimer.seconds());
                    telemetry.addData("Match time", "%.1f s (%.1f s left)", matchTimer.seconds(), timeRemaining());
                    telemetry.addData("Rush mode (<6s)", rushMode ? "MAX SPEED" : "Normal");
                    telemetry.addData("Flower", flowerDown ? "DOWN" : "UP");
                    telemetry.addData("Stuck skips", "%d (%s)", stuckSkips, stuckStepsLog);

                    Pose pose = follower.pose();
                    if (pose != null) {
                        telemetry.addData("Pose", "x: %.1f, y: %.1f, heading: %.1f deg",
                                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                    }
                    if (follower.currentPath() != null) {
                        telemetry.addData("Distance remaining", "%.1f in", follower.distanceToEndpoint());
                    }

                    telemetry.update();
                }
            }
        } finally {
            shutdown();
        }
    }

    // ---- Paths ----
    public Path path1() {
        return Paths.line(start, path1).tangent();
    }

    public Path path2() {
        return Paths.line(path1, point2).tangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.line(point6, point7).tangent();
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8).reverseTangent();
    }

    // ---- Time watcher & max speed helpers ----
    private double timeRemaining() {
        return Math.max(0.0, RobotConstants.AUTO_PERIOD_SECONDS - matchTimer.seconds());
    }

    private boolean isLowTime() {
        return timeRemaining() < RUSH_TIME_REMAINING_SECONDS;
    }

    private void saveForesightSpeedSettings() {
        if (follower != null && follower.algorithm() instanceof Foresight) {
            ForesightConfig cfg = ((Foresight) follower.algorithm()).config;
            savedMaxPathSpeed = cfg.maxPathSpeed.get();
            savedMaxVelocityConstraint = cfg.maxVelocityConstraint.get();
            savedMaxAccelerationConstraint = cfg.maxAccelerationConstraint.get();
            savedMaxBrakingPower = cfg.maxBrakingPower.get();
        }
    }

    private void enableMaxSpeed() {
        rushMode = true;
        if (follower != null && follower.algorithm() instanceof Foresight) {
            ForesightConfig cfg = ((Foresight) follower.algorithm()).config;
            cfg.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
            cfg.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
            cfg.maxAccelerationConstraint.set(ForesightConfig.Constraint.NONE);
            cfg.maxBrakingPower.set(1.0);
        }
    }

    private void restoreForesightSpeedSettings() {
        if (follower != null && follower.algorithm() instanceof Foresight) {
            ForesightConfig cfg = ((Foresight) follower.algorithm()).config;
            if (savedMaxPathSpeed != null) cfg.maxPathSpeed.set(savedMaxPathSpeed);
            if (savedMaxVelocityConstraint != null) cfg.maxVelocityConstraint.set(savedMaxVelocityConstraint);
            if (savedMaxAccelerationConstraint != null) cfg.maxAccelerationConstraint.set(savedMaxAccelerationConstraint);
            if (savedMaxBrakingPower != null) cfg.maxBrakingPower.set(savedMaxBrakingPower);
        }
    }

    // ---- Standalone mini PedroAutoBase helpers ----
    private void updateSubsystems() {
        if (hubs != null) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
        }
        if (flower != null) {
            flower.setPower(flowerDown ? LauncherConfig.FLOWER_LOWER_POWER : LauncherConfig.FLOWER_HOLD_POWER);
        }
        if (follower != null) follower.update();
        if (launcher != null) launcher.update();
        if (intake != null) intake.update();
        if (vision != null) vision.update();
    }

    private void setFlowerDown(boolean down) {
        flowerDown = down;
        if (flower != null) {
            flower.setPower(down ? LauncherConfig.FLOWER_LOWER_POWER : LauncherConfig.FLOWER_HOLD_POWER);
        }
        if (!isShooting) {
            if (down) {
                if (intake != null) intake.on();
                if (launcher != null) {
                    launcher.retractFeeder();
                    launcher.spinUp();
                }
            } else {
                if (intake != null) intake.off();
            }
        }
    }

    private Command flowerDownCommand(boolean down) {
        return instant(() -> setFlowerDown(down));
    }

    private Command intakeOnCommand() {
        return instant(() -> {
            if (launcher != null) launcher.retractFeeder();
            if (intake != null) intake.on();
        });
    }

    private Command followStep(int step, String label, Path path) {
        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                    stepTimer.reset();
                }),
                followOrSkipIfStuck(path),
                instant(() -> pathsCompleted = step)
        );
    }

    // Final park path: never abort early with stuck-skip, and wait until Foresight finishes settling at the endpoint.
    private Command followParkStep(int step, String label, Path path) {
        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                    stepTimer.reset();
                }),
                new CommandBuilder()
                        .setStart(() -> follower.follow(path))
                        .setDone(() -> !follower.isBusy()),
                instant(() -> pathsCompleted = step)
        );
    }

    // Like PedroCommands.follow, but ends early if the robot is stuck (see STUCK_* constants).
    private Command followOrSkipIfStuck(Path path) {
        ElapsedTime stuckTimer = new ElapsedTime();
        Pose[] lastProgressPose = {null};
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    lastProgressPose[0] = follower.pose();
                    stuckTimer.reset();
                })
                .setDone(() -> {
                    if (follower.atParametricEnd()) return true;
                    Pose now = follower.pose();
                    Pose ref = lastProgressPose[0];
                    if (now == null || ref == null) {
                        lastProgressPose[0] = now;
                        stuckTimer.reset();
                        return false;
                    }
                    double moved = Math.hypot(now.x() - ref.x(), now.y() - ref.y());
                    double turned = Math.abs(Math.toDegrees(Angle.error(now.heading(), ref.heading())));
                    if (moved >= STUCK_DISTANCE_IN || turned >= STUCK_TURN_DEG) {
                        lastProgressPose[0] = now;
                        stuckTimer.reset();
                        return false;
                    }
                    if (stuckTimer.seconds() >= STUCK_TIME_SEC) {
                        stuckSkips++;
                        stuckStepsLog = "none".equals(stuckStepsLog)
                                ? stepName
                                : stuckStepsLog + ", " + stepName;
                        follower.hold(now); // stop pushing; the next step takes over right away
                        return true;
                    }
                    return false;
                });
    }

    private Command faceHeadingIfTimeCommand(double targetHeadingRad) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] skip = {false};

        return new CommandBuilder()
                .setStart(() -> {
                    if (isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        stepName = "Skip turn (<6s left)";
                        return;
                    }
                    skip[0] = false;
                    stepName = String.format(Locale.US, "Face %.0f deg", Math.toDegrees(targetHeadingRad));
                    stepTimer.reset();
                    Pose current = follower.pose();
                    follower.hold(new Pose(current.x(), current.y(), targetHeadingRad));
                    timer.reset();
                })
                .setDone(() -> {
                    if (skip[0] || isLowTime()) {
                        if (isLowTime()) enableMaxSpeed();
                        return true;
                    }
                    double headingErrorRad = Math.abs(Angle.error(follower.pose().heading(), targetHeadingRad));
                    return headingErrorRad < Math.toRadians(LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG)
                            || timer.milliseconds() >= LauncherConfig.PEDRO_HEADING_TIMEOUT_MS;
                })
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                });
    }

    private Command scanAndShootIfTimeCommand(int minTagId, int maxTagId, double scanSeconds, boolean keepFlywheelSpinning) {
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime shootTimer = new ElapsedTime();
        boolean[] skip = {false};
        Pose[] shootAnchor = {null};

        Command scan = new CommandBuilder()
                .setStart(() -> {
                    if (isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        stepName = "Skip shoot (<6s left)";
                        return;
                    }
                    skip[0] = false;
                    stepName = "Scan + spinup";
                    stepTimer.reset();
                    isShooting = true;
                    if (follower != null) {
                        follower.stop();
                        shootAnchor[0] = follower.pose();
                    }
                    setFlowerDown(false);
                    if (intake != null) intake.off();
                    if (launcher != null) {
                        launcher.retractFeeder();
                        launcher.spinUp();
                    }
                    scanTimer.reset();
                })
                .setExecute(() -> {
                    if (!skip[0]) counterShootingDrift(shootAnchor[0]);
                })
                .setDone(() -> {
                    if (skip[0]) return true;
                    if (isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        stepName = "Abort scan (<6s left)";
                        return true;
                    }
                    return (vision != null && vision.isHiveTipped(minTagId, maxTagId))
                            || scanTimer.seconds() >= scanSeconds;
                });

        Command finishSpinup = new CommandBuilder()
                .setStart(() -> {
                    if (skip[0] || isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        return;
                    }
                    stepName = "Flywheel spinup";
                    stepTimer.reset();
                    if (launcher != null) launcher.spinUp();
                })
                .setExecute(() -> {
                    if (!skip[0]) counterShootingDrift(shootAnchor[0]);
                })
                .setDone(() -> {
                    if (skip[0]) return true;
                    if (isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        stepName = "Abort spinup (<6s left)";
                        return true;
                    }
                    return launcher == null || launcher.spinSeconds() >= LauncherConfig.SPINUP_SECONDS;
                });

        Command feedBalls = new CommandBuilder()
                .setStart(() -> {
                    if (skip[0] || isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        return;
                    }
                    stepName = "Shooting";
                    stepTimer.reset();
                    if (launcher != null) launcher.feed();
                    if (intake != null) intake.on();
                    shootTimer.reset();
                })
                .setExecute(() -> {
                    if (!skip[0]) counterShootingDrift(shootAnchor[0]);
                })
                .setDone(() -> skip[0] || shootTimer.seconds() >= LauncherConfig.SHOOT_TIME)
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                    if (launcher != null) {
                        if (!keepFlywheelSpinning || skip[0]) launcher.stopFlywheel();
                        launcher.retractFeeder();
                    }
                    if (intake != null) intake.off();
                    isShooting = false;
                });

        return sequential(scan, finishSpinup, feedBalls);
    }

    // Immediate shot without waiting on scan or spinup (flywheel is already spinning; skips if < 6s left).
    private Command shootImmediatelyIfTimeCommand(boolean keepFlywheelSpinning) {
        ElapsedTime shootTimer = new ElapsedTime();
        boolean[] skip = {false};
        Pose[] shootAnchor = {null};

        return new CommandBuilder()
                .setStart(() -> {
                    if (isLowTime()) {
                        skip[0] = true;
                        enableMaxSpeed();
                        stepName = "Skip shoot (<6s left)";
                        return;
                    }
                    skip[0] = false;
                    stepName = "Shooting (hot flywheel)";
                    stepTimer.reset();
                    isShooting = true;
                    if (follower != null) {
                        follower.stop();
                        shootAnchor[0] = follower.pose();
                    }
                    setFlowerDown(false);
                    if (launcher != null) {
                        launcher.spinUp(); // no-op if already spinning
                        launcher.feed();
                    }
                    if (intake != null) intake.on();
                    shootTimer.reset();
                })
                .setExecute(() -> {
                    if (!skip[0]) counterShootingDrift(shootAnchor[0]);
                })
                .setDone(() -> skip[0] || shootTimer.seconds() >= LauncherConfig.SHOOT_TIME)
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                    if (launcher != null) {
                        if (!keepFlywheelSpinning || skip[0]) launcher.stopFlywheel();
                        launcher.retractFeeder();
                    }
                    if (intake != null) intake.off();
                    isShooting = false;
                });
    }

    private void counterShootingDrift(Pose anchor) {
        if (follower == null || anchor == null) return;
        Pose now = follower.pose();
        if (now == null) return;

        double dx = now.x() - anchor.x();
        double dy = now.y() - anchor.y();
        double theta = now.heading();

        // Robot-local drift: +forward = forward, +left = left.
        double driftForward = dx * Math.cos(theta) + dy * Math.sin(theta);
        double driftLeft = -dx * Math.sin(theta) + dy * Math.cos(theta);
        double headingErrorRad = Angle.error(theta, anchor.heading());

        // Push opposite the drift (in Pedro Mecanum: +forward = fwd, +strafe = left, +turn = CCW/left).
        double fwdCmd = Math.abs(driftForward) > SHOOT_DRIFT_DEADBAND_IN
                ? clamp(-driftForward * SHOOT_DRIFT_KP, -SHOOT_DRIFT_MAX_POWER, SHOOT_DRIFT_MAX_POWER)
                : 0.0;
        double strafeCmd = Math.abs(driftLeft) > SHOOT_DRIFT_DEADBAND_IN
                ? clamp(-driftLeft * SHOOT_DRIFT_KP, -SHOOT_DRIFT_MAX_POWER, SHOOT_DRIFT_MAX_POWER)
                : 0.0;
        double turnCmd = Math.abs(Math.toDegrees(headingErrorRad)) > SHOOT_DRIFT_HEADING_DEADBAND_DEG
                ? clamp(headingErrorRad * SHOOT_DRIFT_TURN_KP, -SHOOT_DRIFT_MAX_POWER, SHOOT_DRIFT_MAX_POWER)
                : 0.0;

        if (fwdCmd == 0.0 && strafeCmd == 0.0 && turnCmd == 0.0) {
            follower.stop();
        } else {
            follower.manual(fwdCmd, strafeCmd, turnCmd);
        }
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void shutdown() {
        Scheduler.reset();
        restoreForesightSpeedSettings();
        if (follower != null) follower.drivetrain.stop();
        if (flower != null) flower.setPower(0);
        if (launcher != null) launcher.stop();
        if (intake != null) intake.stop();
        if (vision != null) vision.stop();
    }
}
