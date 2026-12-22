package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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

@Autonomous(name = "Red Audience Raydens Test", group = "autotest")
public class redaudienceraydenstest extends LinearOpMode {

    // Tag ID range for Red Audience hive tip detection.
    private static final int MIN_TAG_ID = RobotConstants.TAG_RED_AUDIENCE_MIN;
    private static final int MAX_TAG_ID = RobotConstants.TAG_RED_AUDIENCE_MAX;

    // Stuck skip (non-final path steps only): if the robot moves less than STUCK_DISTANCE_IN inches
    // for STUCK_TIME_SEC seconds (not turning is fine), give up on that path and go to the next step.
    // Shooting / scanning / turn-to-face steps never use this.
    private static final double STUCK_DISTANCE_IN = 1.0;
    private static final double STUCK_TIME_SEC = 3.0;

    // Anti-drift while shooting: stops Pedro hold() (which uses FLOAT) and pushes opposite
    // any detected drift away from where the robot stopped to shoot.
    private static final double SHOOT_DRIFT_DEADBAND_IN = 0.5;
    private static final double SHOOT_DRIFT_HEADING_DEADBAND_DEG = 2.0;
    private static final double SHOOT_DRIFT_KP = 0.12;        // drive power per inch of drift
    private static final double SHOOT_DRIFT_TURN_KP = 0.5;    // turn power per radian of heading drift
    private static final double SHOOT_DRIFT_MAX_POWER = 0.35; // cap so it never jerks while shooting

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Bottom wall (y ~ 8, audience side) facing +Y (+90 deg) toward the HIVE.
    private final Pose start = poseFactory.of(61.3695, 8.1071, 90);
    private final Pose path1 = poseFactory.of(61.3251, 11.8629, 90.6774);
    private final Pose point2 = poseFactory.of(8.9047, 8.1022, -179.8869);
    private final Pose point2Control1 = poseFactory.of(39.2745, 8.1622, 0);
    private final Pose point3 = poseFactory.of(61.4582, 6.9177, -1.2911);
    private final Pose point4 = poseFactory.of(61.3908, 10.8231, 90.9888);
    private final Pose point5 = poseFactory.of(23.9833, 62.9943, 92.3413);
    private final Pose point6 = poseFactory.of(11.6479, 95.1311, 90.1966);

    // ---- Standalone mini PedroAutoBase state ----
    private Follower follower;
    private Launcher launcher;
    private Intake intake;
    private Vision vision;
    private DcMotorEx flower;

    private int stepCounter = 0;
    private String stepName = "Init";
    private int stuckSkips = 0;
    private String stuckStepsLog = "none";
    private boolean flowerDown = false;
    private boolean isShooting = false;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    // ---- Autonomous routine ----
    public Command autoRoutine() {
        return sequential(
                // Shot #1: scan for hive tip + spin up flywheel, fire preloaded balls, keep flywheel spinning
                scanAndShootCommand(MIN_TAG_ID, MAX_TAG_ID, LauncherConfig.SCAN_TIME, true),

                // Turn intake on for Path 1 through Path 4
                intakeOnCommand(),
                followStep(1, "Path 1 (Intake On)", path1()),
                followStep(2, "Path 2", path2()),
                followStep(3, "Path 3", path3()),
                followStep(4, "Path 4", path4()),

                // Align heading and fire Shot #2 immediately (no scan/spinup wait since flywheel stayed on)
                faceHeadingCommand(start.heading()),
                shootImmediatelyCommand(false),

                // Turn intake off for Path 5 and drive to final park (never stuck-skip the final park path)
                intakeOffCommand(),
                followStep(5, "Path 5 (Intake Off)", path5()),
                followParkStep(6, "Path 6 (Park)", path6()),

                // Hold the final resting pose until autonomous ends (drives back if bumped)
                holdFinalPositionCommand()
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

            if (opModeIsActive()) {
                setFlowerDown(false);
                stepCounter = 0;
                stepName = "Running";

                Command routine = autoRoutine();
                if (RobotConstants.AUTO_START_DELAY_SECONDS > 0) {
                    routine = sequential(
                            instant(() -> stepName = "Start delay"),
                            waitMs(RobotConstants.AUTO_START_DELAY_SECONDS * 1000.0),
                            routine
                    );
                }
                schedule(routine);

                while (opModeIsActive()) {
                    updateSubsystems();
                    Scheduler.execute();

                    telemetry.addData("Step", "%d: %s", stepCounter, stepName);
                    telemetry.addData("Match time", "%.1f s", matchTimer.seconds());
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
        return Paths.curve(path1, point2Control1, point2).tangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).linear(point5, point6);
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

    private Command intakeOnCommand() {
        return instant(() -> {
            if (launcher != null) launcher.retractFeeder();
            if (intake != null) intake.on();
        });
    }

    private Command intakeOffCommand() {
        return instant(() -> {
            if (intake != null) intake.off();
        });
    }

    private Command followStep(int step, String label, Path path) {
        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                }),
                followOrSkipIfStuck(path)
        );
    }

    // Final park path: follow with Foresight, and if it stalls, veers off course, or finishes
    // away from the endpoint, use shoot-drift correction (counterShootingDrift) to drive back onto path.endPose().
    private Command followParkStep(int step, String label, Path path) {
        ElapsedTime stuckTimer = new ElapsedTime();
        Pose[] lastProgressPose = {null};
        double[] closestDistToTarget = {Double.POSITIVE_INFINITY};
        double[] lastProgressDist = {Double.POSITIVE_INFINITY};
        boolean[] correcting = {false};
        Pose targetPose = path.endPose();

        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                }),
                new CommandBuilder()
                        .setStart(() -> {
                            correcting[0] = false;
                            follower.follow(path);
                            Pose startPose = follower.pose();
                            lastProgressPose[0] = startPose;
                            double startDist = startPose != null && targetPose != null
                                    ? Math.hypot(startPose.x() - targetPose.x(), startPose.y() - targetPose.y())
                                    : Double.POSITIVE_INFINITY;
                            closestDistToTarget[0] = startDist;
                            lastProgressDist[0] = startDist;
                            stuckTimer.reset();
                        })
                        .setExecute(() -> {
                            if (correcting[0]) {
                                counterShootingDrift(targetPose);
                            }
                        })
                        .setDone(() -> {
                            Pose now = follower.pose();
                            if (!correcting[0]) {
                                if (!follower.isBusy()) {
                                    if (isNearPose(targetPose)) {
                                        return true;
                                    }
                                    correcting[0] = true;
                                    stepName = label + " (drift fix)";
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                    return false;
                                }
                                if (now == null || targetPose == null) {
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                    return false;
                                }
                                double distToTarget = Math.hypot(now.x() - targetPose.x(), now.y() - targetPose.y());
                                boolean veeredOffCourse = distToTarget > closestDistToTarget[0] + 3.0;
                                if (distToTarget < closestDistToTarget[0]) {
                                    closestDistToTarget[0] = distToTarget;
                                }
                                if (distToTarget <= lastProgressDist[0] - STUCK_DISTANCE_IN) {
                                    lastProgressDist[0] = distToTarget;
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                    return false;
                                }
                                if (veeredOffCourse || stuckTimer.seconds() >= STUCK_TIME_SEC) {
                                    correcting[0] = true;
                                    stepName = label + " (drift fix)";
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                }
                                return false;
                            } else {
                                if (isNearPose(targetPose)) {
                                    return true;
                                }
                                Pose ref = lastProgressPose[0];
                                if (now == null || ref == null) {
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                    return false;
                                }
                                double moved = Math.hypot(now.x() - ref.x(), now.y() - ref.y());
                                if (moved >= STUCK_DISTANCE_IN) {
                                    lastProgressPose[0] = now;
                                    stuckTimer.reset();
                                    return false;
                                }
                                return stuckTimer.seconds() >= STUCK_TIME_SEC;
                            }
                        })
                        .setEnd(interrupted -> {
                            if (follower != null) follower.stop();
                        })
        );
    }

    // Holds whatever final pose the robot finished in until auto ends, driving back if bumped.
    private Command holdFinalPositionCommand() {
        Pose[] holdPose = {null};
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Hold final position";
                    holdPose[0] = follower != null ? follower.pose() : null;
                })
                .setExecute(() -> counterShootingDrift(holdPose[0]))
                .setDone(() -> false)
                .setEnd(interrupted -> {
                    if (follower != null) follower.stop();
                });
    }

    // Like PedroCommands.follow, but ends early if the robot doesn't move STUCK_DISTANCE_IN in STUCK_TIME_SEC.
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
                    if (moved >= STUCK_DISTANCE_IN) {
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

    private boolean isNearPose(Pose target) {
        if (follower == null || target == null) return true;
        Pose now = follower.pose();
        if (now == null) return true;
        double dist = Math.hypot(now.x() - target.x(), now.y() - target.y());
        double headingErrDeg = Math.abs(Math.toDegrees(Angle.error(now.heading(), target.heading())));
        return dist <= SHOOT_DRIFT_DEADBAND_IN && headingErrDeg <= SHOOT_DRIFT_HEADING_DEADBAND_DEG;
    }

    private Command faceHeadingCommand(double targetHeadingRad) {
        ElapsedTime timer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = String.format(Locale.US, "Face %.0f deg", Math.toDegrees(targetHeadingRad));
                    Pose current = follower.pose();
                    follower.hold(new Pose(current.x(), current.y(), targetHeadingRad));
                    timer.reset();
                })
                .setDone(() -> {
                    double headingErrorRad = Math.abs(Angle.error(follower.pose().heading(), targetHeadingRad));
                    return headingErrorRad < Math.toRadians(LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG)
                            || timer.milliseconds() >= LauncherConfig.PEDRO_HEADING_TIMEOUT_MS;
                })
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                });
    }

    private Command scanAndShootCommand(int minTagId, int maxTagId, double scanSeconds, boolean keepFlywheelSpinning) {
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime shootTimer = new ElapsedTime();
        Pose[] shootAnchor = {null};

        Command scan = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Scan + spinup";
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
                .setExecute(() -> counterShootingDrift(shootAnchor[0]))
                .setDone(() -> (vision != null && vision.isHiveTipped(minTagId, maxTagId))
                        || scanTimer.seconds() >= scanSeconds);

        Command finishSpinup = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Flywheel spinup";
                    if (launcher != null) launcher.spinUp();
                })
                .setExecute(() -> counterShootingDrift(shootAnchor[0]))
                .setDone(() -> launcher == null || launcher.spinSeconds() >= LauncherConfig.SPINUP_SECONDS);

        Command feedBalls = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting";
                    if (launcher != null) launcher.feed();
                    if (intake != null) intake.on();
                    shootTimer.reset();
                })
                .setExecute(() -> counterShootingDrift(shootAnchor[0]))
                .setDone(() -> shootTimer.seconds() >= LauncherConfig.SHOOT_TIME)
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                    if (launcher != null) {
                        if (!keepFlywheelSpinning) launcher.stopFlywheel();
                        launcher.retractFeeder();
                    }
                    if (intake != null) intake.off();
                    isShooting = false;
                });

        return sequential(scan, finishSpinup, feedBalls);
    }

    // Immediate shot without waiting on scan or spinup (flywheel is already spinning from Shot #1).
    private Command shootImmediatelyCommand(boolean keepFlywheelSpinning) {
        ElapsedTime shootTimer = new ElapsedTime();
        Pose[] shootAnchor = {null};

        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting (hot flywheel)";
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
                .setExecute(() -> counterShootingDrift(shootAnchor[0]))
                .setDone(() -> shootTimer.seconds() >= LauncherConfig.SHOOT_TIME)
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                    if (launcher != null) {
                        if (!keepFlywheelSpinning) launcher.stopFlywheel();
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
        if (follower != null) follower.drivetrain.stop();
        if (flower != null) flower.setPower(0);
        if (launcher != null) launcher.stop();
        if (intake != null) intake.stop();
        if (vision != null) vision.stop();
    }
}
