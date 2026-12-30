package org.firstinspires.ftc.teamcode.opmodes.tests.redaudience;

import org.firstinspires.ftc.teamcode.opmodes.tests.EthanLauncher;
import org.firstinspires.ftc.teamcode.opmodes.tests.EthanVision;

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
import com.pedropathing.math.Twist;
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
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "Red Audience Ethan Aim", group = "autotest")
public class RedAudienceEthanAim extends LinearOpMode {

    // Tag ID range for Red Audience hive tip detection.
    private static final int MIN_TAG_ID = RobotConstants.TAG_RED_AUDIENCE_MIN;
    private static final int MAX_TAG_ID = RobotConstants.TAG_RED_AUDIENCE_MAX;

    // Stuck skip (non-final path steps only): if the robot moves less than STUCK_DISTANCE_IN inches
    // for STUCK_TIME_SEC seconds (not turning is fine), give up on that path and go to the next step.
    // Shooting / scanning / turn-to-face steps never use this.
    private static final double STUCK_DISTANCE_IN = 1.0;
    private static final double STUCK_TIME_SEC = 3.0;

    // Slow speed limit on Path 2 so balls along the wall don't scatter when intaking.
    private static final double PATH_2_MAX_SPEED = 0.49;
    private static final double PATH_rest_MAX_SPEED = 0.80;
    private static final double SHOT_2_SCAN_SECONDS = 1.0;
    private static final double FACE_HEADING_FAST_TIMEOUT_MS = 700;
    private static final double SHOT_2_AUTO_AIM_TIMEOUT_SEC = 1.0;
    private static final double ALT_AUTO_AIM_TIMEOUT_SEC = 0.8;
    private static final double AUTO_AIM_NO_TARGET_BAILOUT_SEC = 0.35;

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
    private final Pose point3 = poseFactory.of(58.4582, 6.9177, -1.2911);
    private final Pose point4 = poseFactory.of(61.3908, 10.8231, 90.9888);
    private final Pose point5 = poseFactory.of(23.9833, 62.9943, 92.3413);
    private final Pose point6 = poseFactory.of(13.0, 95.1311, 90.1966);

    // Alternate fallback poses if Shot #2 does not see an AprilTag after 5 seconds:
    // crosses the field directly from Shot #2 to Red Scoring shooting pose (altPoint3), shoots, then parks at altPoint4.
    private final Pose altPoint1 = poseFactory.of(61.122, 11.6951, 87.6533);
    private final Pose altPoint3 = poseFactory.of(61.1785, 129.498, -93.2127);
    private final Pose altPoint4 = poseFactory.of(15.5826, 95.5986, 36.6299);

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
    private boolean isAiming = false;
    private boolean secondShotTagSeen = false;
    private String secondShotScanStatus = "Pending";

    private final ElapsedTime matchTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    // ---- Autonomous routine ----
    public Command autoRoutine() {
        return sequential(
                // Shot #1: scan for hive tip + spin up flywheel, auto-aim, fire preloaded balls
                scanAndShootCommand(MIN_TAG_ID, MAX_TAG_ID, LauncherConfig.SCAN_TIME, true),

                // Turn intake on for Path 1 through Path 4
                intakeOnCommand(),
                followStep(1, "Path 1 (Intake On)", path1(),PATH_rest_MAX_SPEED),
                followStep(2, "Path 2 (Slow Intake)", path2(), PATH_2_MAX_SPEED),
                followStep(3, "Path 3", path3(),PATH_rest_MAX_SPEED),
                followStep(4, "Path 4", path4(),PATH_rest_MAX_SPEED),

                // Align heading and scan up to 5 seconds for Red Audience AprilTags before Shot #2.
                faceHeadingCommand(start.heading()),
                scanForSecondShotCommand(MIN_TAG_ID, MAX_TAG_ID, SHOT_2_SCAN_SECONDS),
                conditional(
                        () -> secondShotTagSeen,
                        // Tag seen: auto-aim, fire Shot #2 at Audience, then follow Path 5 & 6 to park.
                        sequential(
                                autoAimCommand(SHOT_2_AUTO_AIM_TIMEOUT_SEC),
                                shootImmediatelyCommand(false),
                                intakeOffCommand(),
                                followStep(5, "Path 5 (Intake Off)", path5()),
                                followParkStep(6, "Path 6 (Park)", path6()),
                                holdFinalPositionCommand()
                        ),
                        // No tag seen after 5s: cross field straight to Red Scoring pose, shoot full SHOOT_TIME, then park at altPoint4.
                        lazy(() -> {
                            Pose fromPose = (follower != null && follower.pose() != null)
                                    ? follower.pose()
                                    : altPoint1;
                            return sequential(
                                    intakeOffCommand(),
                                    followStep(5, "Alt Path (Cross to Scoring)", altPathToScoring(fromPose)),
                                    autoAimCommand(ALT_AUTO_AIM_TIMEOUT_SEC),
                                    shootImmediatelyCommand(false),
                                    followParkStep(6, "Alt Path (Park)", altPath4()),
                                    holdFinalPositionCommand()
                            );
                        })
                )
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

        launcher = new EthanLauncher(hardwareMap, telemetry,
                () -> vision != null && vision.hasPythonTarget() ? vision.getPythonRangeInches() : 0);
        launcher.init();

        intake = new Intake(hardwareMap, telemetry);
        intake.init();

        vision = new EthanVision(hardwareMap, telemetry,
                () -> follower != null ? follower.pose() : null,
                () -> ((EthanLauncher) launcher).getTargetVelocity());
        vision.init();
        vision.enablePythonAutoAim(Vision.ALLIANCE_RED);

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
                secondShotTagSeen = false;
                secondShotScanStatus = "Pending";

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

                    double timeLeft = Math.max(0.0, RobotConstants.AUTO_PERIOD_SECONDS - matchTimer.seconds());
                    telemetry.addData("Step", "%d: %s", stepCounter, stepName);
                    telemetry.addData("Match time", "%.1f s (%.1f s left)", matchTimer.seconds(), timeLeft);
                    telemetry.addData("Shot 2 scan", secondShotScanStatus);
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

    // ---- Alternate fallback paths (when Shot #2 scan finds no tag) ----
    public Path altPathToScoring(Pose fromPose) {
        return Paths.line(fromPose, altPoint3).reverseTangent();
    }

    public Path altPath4() {
        return Paths.line(altPoint3, altPoint4).reverseTangent();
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
        if (vision != null) {
            vision.update();
            Pose pose = follower != null ? follower.pose() : null;
            Twist twist = follower != null ? follower.twist() : null;
            double headingDeg = pose != null ? Math.toDegrees(pose.heading()) : 0.0;
            double vx = twist != null ? twist.vx : 0.0;
            double vy = twist != null ? twist.vy : 0.0;
            double omega = twist != null ? twist.omega : 0.0;
            double launcherVel = launcher != null ? launcher.getVelocity() : 0.0;
            vision.updatePythonAim(omega, launcherVel, LauncherConfig.TARGET_VELOCITY, LauncherConfig.VELOCITY_TOLERANCE);
            vision.updatePythonInputs(
                    headingDeg,
                    launcherVel,
                    LauncherConfig.TARGET_VELOCITY,
                    omega,
                    vx,
                    vy,
                    isAiming,
                    vision.isAutoAimLocked(),
                    isShooting ? 4 : 0
            );
        }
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
        return followStep(step, label, path, ForesightConfig.Constraint.NONE);
    }

    private Command followStep(int step, String label, Path path, double maxPathSpeed) {
        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                }),
                followOrSkipIfStuck(path, maxPathSpeed)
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
    private Command followOrSkipIfStuck(Path path, double maxPathSpeed) {
        ElapsedTime stuckTimer = new ElapsedTime();
        Pose[] lastProgressPose = {null};
        Double[] prevMaxPathSpeed = {null};
        return new CommandBuilder()
                .setStart(() -> {
                    if (maxPathSpeed != ForesightConfig.Constraint.NONE
                            && follower.algorithm() instanceof Foresight) {
                        ForesightConfig cfg = ((Foresight) follower.algorithm()).config;
                        prevMaxPathSpeed[0] = cfg.maxPathSpeed.get();
                        cfg.maxPathSpeed.set(maxPathSpeed);
                    }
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
                })
                .setEnd(interrupted -> {
                    if (prevMaxPathSpeed[0] != null
                            && follower != null
                            && follower.algorithm() instanceof Foresight) {
                        ((Foresight) follower.algorithm()).config.maxPathSpeed.set(prevMaxPathSpeed[0]);
                        prevMaxPathSpeed[0] = null;
                    }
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
        boolean[] alreadyAligned = {false};
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = String.format(Locale.US, "Face %.0f deg", Math.toDegrees(targetHeadingRad));
                    Pose current = follower.pose();
                    double headingErrorRad = Math.abs(Angle.error(current.heading(), targetHeadingRad));
                    alreadyAligned[0] = headingErrorRad < Math.toRadians(LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG);
                    if (!alreadyAligned[0]) {
                        follower.hold(new Pose(current.x(), current.y(), targetHeadingRad));
                    }
                    timer.reset();
                })
                .setDone(() -> {
                    if (alreadyAligned[0]) return true;
                    double headingErrorRad = Math.abs(Angle.error(follower.pose().heading(), targetHeadingRad));
                    return headingErrorRad < Math.toRadians(LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG)
                            || timer.milliseconds() >= FACE_HEADING_FAST_TIMEOUT_MS;
                })
                .setEnd(endCondition -> {
                    if (follower != null) follower.stop();
                });
    }

    private Command autoAimCommand(double timeoutSec) {
        ElapsedTime aimTimer = new ElapsedTime();
        ElapsedTime noTargetTimer = new ElapsedTime();
        ElapsedTime wallStallTimer = new ElapsedTime();
        Pose[] lastPose = {null};
        boolean[] wallStalled = {false};

        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Auto Aim";
                    isAiming = true;
                    if (vision != null) vision.resetPythonAimPid();
                    aimTimer.reset();
                    noTargetTimer.reset();
                    wallStallTimer.reset();
                    lastPose[0] = follower != null ? follower.pose() : null;
                    wallStalled[0] = false;
                })
                .setExecute(() -> {
                    if (follower == null || vision == null) return;
                    if (vision.hasPythonTarget()) {
                        noTargetTimer.reset();
                        if (vision.isAutoAimLocked()) {
                            follower.stop();
                        } else {
                            double fwd = wallStalled[0] ? 0.0 : vision.getAutoAimForward();
                            follower.manual(fwd, 0.0, vision.getAutoAimTurn());
                        }
                    } else {
                        follower.stop();
                    }
                })
                .setDone(() -> {
                    if (vision == null) return true;
                    if (vision.isAutoAimLocked()) return true;
                    if (aimTimer.seconds() >= timeoutSec) return true;
                    if (!vision.hasPythonTarget()) {
                        return noTargetTimer.seconds() >= AUTO_AIM_NO_TARGET_BAILOUT_SEC;
                    }
                    Pose now = follower != null ? follower.pose() : null;
                    Pose ref = lastPose[0];
                    if (now != null && ref != null) {
                        double moved = Math.hypot(now.x() - ref.x(), now.y() - ref.y());
                        if (moved >= 0.35 || Math.abs(vision.getAutoAimForward()) < 0.05) {
                            lastPose[0] = now;
                            wallStallTimer.reset();
                        } else if (wallStallTimer.seconds() >= 0.8) {
                            wallStalled[0] = true;
                            return vision.isPythonYawAligned();
                        }
                    }
                    return false;
                })
                .setEnd(interrupted -> {
                    if (follower != null) follower.stop();
                });
    }

    private Command scanAndShootCommand(int minTagId, int maxTagId, double scanSeconds, boolean keepFlywheelSpinning) {
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime spinupWallTimer = new ElapsedTime();
        ElapsedTime shootTimer = new ElapsedTime();
        Pose[] shootAnchor = {null};
        Pose[] lastAimPose = {null};
        boolean[] wallStalled = {false};

        Command scan = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Scan + spinup";
                    isShooting = true;
                    isAiming = true;
                    if (vision != null) vision.resetPythonAimPid();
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
                    stepName = "Spinup + Auto Aim";
                    if (launcher != null) launcher.spinUp();
                    spinupWallTimer.reset();
                    lastAimPose[0] = follower != null ? follower.pose() : null;
                    wallStalled[0] = false;
                })
                .setExecute(() -> {
                    if (vision != null && vision.hasPythonTarget() && !vision.isAutoAimLocked()) {
                        Pose now = follower != null ? follower.pose() : null;
                        Pose ref = lastAimPose[0];
                        if (now != null && ref != null) {
                            double moved = Math.hypot(now.x() - ref.x(), now.y() - ref.y());
                            if (moved >= 0.35 || Math.abs(vision.getAutoAimForward()) < 0.05) {
                                lastAimPose[0] = now;
                                spinupWallTimer.reset();
                            } else if (spinupWallTimer.seconds() >= 0.8) {
                                wallStalled[0] = true;
                            }
                        }
                        double fwd = wallStalled[0] ? 0.0 : vision.getAutoAimForward();
                        double turn = vision.getAutoAimTurn();
                        if (fwd == 0.0 && turn == 0.0) {
                            counterShootingDrift(shootAnchor[0]);
                        } else if (follower != null) {
                            follower.manual(fwd, 0.0, turn);
                            shootAnchor[0] = now;
                        }
                    } else {
                        counterShootingDrift(shootAnchor[0]);
                    }
                })
                .setDone(() -> launcher == null || launcher.spinSeconds() >= LauncherConfig.SPINUP_SECONDS);

        Command feedBalls = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting";
                    if (follower != null) {
                        follower.stop();
                        shootAnchor[0] = follower.pose();
                    }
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
                    isAiming = false;
                });

        return sequential(scan, finishSpinup, feedBalls);
    }

    // Scans up to scanSeconds for an AprilTag in [minTagId, maxTagId] before Shot #2.
    // Sets secondShotTagSeen = true if spotted, or false if nothing is seen before timeout.
    private Command scanForSecondShotCommand(int minTagId, int maxTagId, double scanSeconds) {
        ElapsedTime scanTimer = new ElapsedTime();
        Pose[] scanAnchor = {null};

        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shot #2 Scan (5s)";
                    secondShotTagSeen = false;
                    secondShotScanStatus = "Scanning";
                    isAiming = true;
                    if (vision != null) vision.resetPythonAimPid();
                    if (follower != null) {
                        follower.stop();
                        scanAnchor[0] = follower.pose();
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
                    counterShootingDrift(scanAnchor[0]);
                    if (vision != null && vision.isHiveTipped(minTagId, maxTagId)) {
                        secondShotTagSeen = true;
                    }
                })
                .setDone(() -> secondShotTagSeen || scanTimer.seconds() >= scanSeconds)
                .setEnd(interrupted -> {
                    if (follower != null) follower.stop();
                    secondShotScanStatus = secondShotTagSeen ? "TAG SEEN" : "NONE -> Alt Path";
                    isAiming = false;
                });
    }

    // Immediate shot without waiting on scan or spinup (flywheel is already spinning from Shot #1).
    private Command shootImmediatelyCommand(boolean keepFlywheelSpinning) {
        ElapsedTime shootTimer = new ElapsedTime();
        Pose[] shootAnchor = {null};

        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting (hot flywheel)";
                    isShooting = true;
                    isAiming = true;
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
                    isAiming = false;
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
