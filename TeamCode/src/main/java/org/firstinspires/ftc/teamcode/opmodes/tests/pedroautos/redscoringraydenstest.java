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

@Autonomous(name = "Red Scoring Raydens Test", group = "autotest")
public class redscoringraydenstest extends LinearOpMode {

    // Tag ID range for hive tip detection (switch to TAG_RED_AUDIENCE_MIN/MAX if on the audience side).
    private static final int MIN_TAG_ID = RobotConstants.TAG_RED_SCORING_MIN;
    private static final int MAX_TAG_ID = RobotConstants.TAG_RED_SCORING_MAX;

    // Stuck skip (path steps only): if the robot moves less than STUCK_DISTANCE_IN inches
    // (and turns less than STUCK_TURN_DEG) for STUCK_TIME_SEC, give up on that path and go to the next step.
    // Shooting / scanning / turn-to-face steps never use this, so the robot still stays still to shoot.
    private static final double STUCK_DISTANCE_IN = 1.0;
    private static final double STUCK_TIME_SEC = 1.0;
    private static final double STUCK_TURN_DEG = 10.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.3695, 8.1071, 90);
    private final Pose path1 = poseFactory.of(61.3251, 11.8629, 90.6774);
    private final Pose point2 = poseFactory.of(8.9047, 8.1022, -179.8869);
    private final Pose point2Control1 = poseFactory.of(39.2745, 8.1622, 0);
    private final Pose point3 = poseFactory.of(61.4582, 6.9177, -1.2911);
    private final Pose point4 = poseFactory.of(61.3908, 10.8231, 90.9888);
    private final Pose point5 = poseFactory.of(23.9833, 62.9943, 92.3413);
    private final Pose point5Control1 = poseFactory.of(25.3151, 30.4226, 0);
    private final Pose point6 = poseFactory.of(12.6281, 94.4538, 109.847);

    // ---- Standalone mini PedroAutoBase state ----
    private Follower follower;
    private Launcher launcher;
    private Intake intake;
    private Vision vision;
    private DcMotorEx flower;

    private int stepCounter = 0;
    private String stepName = "Init";
    private int stuckSkips = 0;
    private String lastStuckStep = "none";
    private boolean flowerDown = false;
    private boolean isShooting = false;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    // ---- Autonomous routine ----
    public Command autoRoutine() {
        return sequential(
                // Fire preloaded balls before starting Path 1
                scanAndShootCommand(MIN_TAG_ID, MAX_TAG_ID, LauncherConfig.SCAN_TIME),

                // Turn intake on for Path 1 through Path 4
                intakeOnCommand(),
                followStep(1, "Path 1 (Intake On)", path1()),
                followStep(2, "Path 2", path2()),
                followStep(3, "Path 3", path3()),
                followStep(4, "Path 4", path4()),

                // Align heading and launch again after Path 4
                faceHeadingCommand(start.heading()),
                scanAndShootCommand(MIN_TAG_ID, MAX_TAG_ID, LauncherConfig.SCAN_TIME),

                // Turn intake off for Path 5 and finish the rest
                intakeOffCommand(),
                followStep(5, "Path 5 (Intake Off)", path5()),
                followStep(6, "Path 6", path6())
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
                    telemetry.addData("Stuck skips", "%d (last: %s)", stuckSkips, lastStuckStep);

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
        return Paths.curve(point4, point5Control1, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).tangent();
    }

    // ---- Standalone mini PedroAutoBase helpers ----
    private void updateSubsystems() {
        if (hubs != null) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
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
                        lastStuckStep = stepName;
                        follower.hold(now); // stop pushing; the next step takes over right away
                        return true;
                    }
                    return false;
                });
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
                });
    }

    private Command scanAndShootCommand(int minTagId, int maxTagId, double scanSeconds) {
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime shootTimer = new ElapsedTime();

        Command scan = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Scan + spinup";
                    isShooting = true;
                    setFlowerDown(false);
                    if (intake != null) intake.off();
                    if (launcher != null) {
                        launcher.retractFeeder();
                        launcher.spinUp();
                    }
                    scanTimer.reset();
                })
                .setDone(() -> (vision != null && vision.isHiveTipped(minTagId, maxTagId))
                        || scanTimer.seconds() >= scanSeconds);

        Command finishSpinup = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Flywheel spinup";
                    if (launcher != null) launcher.spinUp();
                })
                .setDone(() -> launcher == null || launcher.spinSeconds() >= LauncherConfig.SPINUP_SECONDS);

        Command feedBalls = new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting";
                    if (launcher != null) launcher.feed();
                    if (intake != null) intake.on();
                    shootTimer.reset();
                })
                .setDone(() -> shootTimer.seconds() >= LauncherConfig.SHOOT_TIME)
                .setEnd(endCondition -> {
                    if (launcher != null) {
                        launcher.stopFlywheel();
                        launcher.retractFeeder();
                    }
                    if (intake != null) intake.off();
                    isShooting = false;
                });

        return sequential(scan, finishSpinup, feedBalls);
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
