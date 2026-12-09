package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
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
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Shared base class for Pedro Pathing v3 + Ivy autonomous OpModes.
 * Handles hardware init, bulk caching, Dashboard telemetry, non-blocking Ivy
 * commands for scanning/shooting/heading alignment, and safe shutdown.
 */
public abstract class PedroAutoBase extends LinearOpMode {

    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected Follower follower;
    protected Launcher launcher;
    protected Intake intake;
    protected Vision vision;
    protected DcMotorEx flower;

    protected int stepCounter = 0;
    protected String stepName = "Init";
    protected boolean flowerDown = false;
    protected boolean isShooting = false;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    protected abstract Pose getStartPose();

    protected abstract Command buildAutoRoutine();

    @Override
    public final void runOpMode() {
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
        follower.setPose(getStartPose());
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

                Command routine = buildAutoRoutine();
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

    protected void setFlowerDown(boolean down) {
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

    protected Command flowerDownCommand(boolean down) {
        return instant(() -> setFlowerDown(down));
    }

    protected Command followStep(int step, String label, Path path) {
        return sequential(
                instant(() -> {
                    stepCounter = step;
                    stepName = label;
                }),
                follow(follower, path)
        );
    }

    /**
     * Holds current (x, y) while turning to targetHeadingRad, using shortest wrapped
     * angular error and LauncherConfig timeout/tolerance values.
     */
    protected Command faceHeadingCommand(double targetHeadingRad) {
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

    /**
     * Spins up the flywheel immediately while scanning for the hive's AprilTag cluster,
     * waits until SPINUP_SECONDS has elapsed (overlapping with scan time), then feeds for SHOOT_TIME.
     */
    protected Command scanAndShootCommand(int minTagId, int maxTagId, double scanSeconds) {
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
                    //if (intake != null) intake.off();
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
