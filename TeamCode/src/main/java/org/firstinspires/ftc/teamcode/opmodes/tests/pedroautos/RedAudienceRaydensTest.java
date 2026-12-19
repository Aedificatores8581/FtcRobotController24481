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
import com.pedropathing.math.Velocity;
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

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

@Autonomous(name = "Red Audience Raydens Test", group = "autotest")
public class RedAudienceRaydensTest extends LinearOpMode {

    // Count progress along the path, not sideways drift or rotation in place.
    private static final double MIN_PROGRESS_IN = 0.5;
    private static final double NO_PROGRESS_SECONDS = 1.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Bottom wall (y ~ 8, audience side) facing +Y (+90 deg) toward the HIVE.
    private final Pose start = poseFactory.of(61.3695, 8.1071, 90);
    private final Pose leave = poseFactory.of(61.3251, 11.8629, 90.6774);
    private final Pose garden = poseFactory.of(8.9047, 8.1022, -179.8869);
    private final Pose gardenControl = poseFactory.of(39.2745, 8.1622, 0);
    // Back out before turning. X=24 clears the side flower and the HIVE frame.
    private final Pose laneEntry = poseFactory.of(24, 25, -180);
    private final Pose laneExit = poseFactory.of(24, 94, -90);
    private final Pose farShot = poseFactory.of(58.8042, 128.4604, -90);
    private final Pose flowerStage = poseFactory.of(46.75, 117, 90);
    private static final double FLOWER_EDGE_Y = 137.7; // field-facing edge, not the wall
    private final Pose park = poseFactory.of(10, 98.62, 90);

    // ---- Hardware and telemetry ----
    private Follower follower;
    private Launcher launcher;
    private Intake intake;
    private Vision vision;
    private DcMotorEx flower;

    private int stepCounter = 0;
    private String stepName = "Init";
    private boolean stalled;
    private int progressSegment;
    private boolean barDown;
    private boolean flowerReached;
    private boolean gardenFed;
    private double farReferenceTy = Double.NaN;
    private double farTy = Double.NaN;
    private Pose holdTarget;
    private final ElapsedTime progressTimer = new ElapsedTime();
    private double remainingAtCheckpoint;
    private String scoreStatus = "Preload pending";
    private String parkStatus = "Pending";
    private boolean poseSettled;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private List<LynxModule> hubs;

    // ---- Autonomous routine ----
    public Command autoRoutine() {
        Command scoring = sequential(
                // Tip 1: preloads into the audience CELL. Keep the wheel spinning between loads.
                hold(follower, start),
                instant(() -> {
                    stepName = "Preload: scan + spinup";
                    launcher.spinUp();
                }),
                parallel(scanAudience(),
                        waitUntil(() -> launcher.spinSeconds() >= LauncherConfig.PEDRO_SPINUP_SECONDS)),
                feedBalls(),
                instant(() -> {
                    scoreStatus = "Preload fed; first tip assumed";
                    intake.on();
                }),
                drive("Leave start", Paths.line(start, leave).tangent()),
                drive("Collect garden", Paths.curve(leave, gardenControl, garden).tangent()),
                drive("Cross red lane to scoring CELL", gardenToScoring()),
                instant(intake::off),

                // Tip 2 needs two loads of four into the SAME far CELL.
                farVolley(false),
                lazy(this::flowerCycle)
        );
        return sequential(
                scoring.until(() -> stalled || scoringSecondsLeft() <= 0),
                instant(() -> {
                    follower.stop();
                    launcher.stopFlywheel();
                    launcher.retractFeeder();
                    intake.off();
                    if (stalled) scoreStatus = "Stalled: " + stepName;
                    else if (scoringSecondsLeft() <= 0) scoreStatus = "Park reserve reached";
                    stalled = false;
                    parkStatus = "Driving to A5";
                }),
                lazy(this::clearFlower),
                lazy(this::parkFromHere)
        );
    }

    private double scoringSecondsLeft() {
        return RobotConstants.AUTO_PERIOD_SECONDS - matchTimer.seconds() - parkReserveSeconds();
    }

    protected double parkReserveSeconds() {
        return LauncherConfig.PEDRO_PARK_RESERVE_SEC;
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
            flower.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            flower.setPower(0);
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
                intake.off();
                // Maintain a light upward bias except during the dedicated flower pickup.
                if (flower != null) flower.setPower(-Math.abs(LauncherConfig.FLOWER_HOLD_POWER));

                Command routine = autoRoutine();
                if (RobotConstants.AUTO_START_DELAY_SECONDS > 0) {
                    routine = sequential(
                            instant(() -> stepName = "Start delay"),
                            waitMs(RobotConstants.AUTO_START_DELAY_SECONDS * 1000.0),
                            routine
                    );
                }
                schedule(routine);

                while (opModeIsActive() && matchTimer.seconds() < RobotConstants.AUTO_PERIOD_SECONDS) {
                    updateSubsystems();
                    Scheduler.execute();

                    telemetry.addData("Step", "%d: %s", stepCounter, stepName);
                    telemetry.addData("Match time", "%.1f s", matchTimer.seconds());
                    telemetry.addData("Flower power", flower == null ? "Not configured" : flower.getPower());
                    telemetry.addData("Scoring", scoreStatus);
                    telemetry.addData("Far CELL ty", "reference %.1f, scan %.1f deg", farReferenceTy, farTy);
                    telemetry.addData("Time before park", "%.1f s", scoringSecondsLeft());
                    telemetry.addData("A5 park", parkStatus);

                    Pose pose = follower.pose();
                    if (pose != null) {
                        telemetry.addData("Pose", "x: %.1f, y: %.1f, heading: %.1f deg",
                                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                        if (holdTarget != null) {
                            telemetry.addData("Target error", "%.2f in, %.1f deg",
                                    pose.distance(holdTarget), Math.toDegrees(Angle.error(pose.heading(), holdTarget.heading())));
                            Velocity velocity = follower.velocity();
                            telemetry.addData("Chassis motion", "%.2f in/s, %.1f deg/s",
                                    velocity.linSpeed(), Math.toDegrees(velocity.omega));
                        }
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
    private Path gardenToScoring() {
        return Paths.path(
                Paths.curve(garden, poseFactory.of(24, 8.1, 0), laneEntry).constant(laneEntry),
                Paths.line(laneEntry, laneExit).linear(laneEntry, laneExit),
                Paths.curve(laneExit, poseFactory.of(24, 116, 0),
                        poseFactory.of(farShot.x(), 110, 0), farShot).constant(farShot)
        );
    }

    private Command flowerCycle() {
        // Don't collect a second load if the garden load was never fed.
        if (!gardenFed) return instant(() -> stepName = "Skip flower");
        if (flower == null) return instant(() -> scoreStatus = "No flower motor");
        if (!Double.isFinite(farReferenceTy)) return instant(() -> scoreStatus = "No far CELL reference");
        if (scoringSecondsLeft() < LauncherConfig.PEDRO_FLOWER_TRAVEL_SEC + LauncherConfig.PEDRO_FEED_SECONDS) {
            return instant(() -> scoreStatus = "Garden fed; not enough time for flower");
        }
        double contactY = FLOWER_EDGE_Y - LauncherConfig.FLOWER_FRONT_REACH_IN;
        if (!(contactY > flowerStage.y() && contactY <= FLOWER_EDGE_Y - 8.5)) {
            return instant(() -> scoreStatus = "Check flower reach / chassis clearance");
        }
        Pose contact = poseFactory.of(flowerStage.x(), contactY, 90);
        return sequential(
                drive("Face flower", Paths.line(farShot, flowerStage).linear(farShot, flowerStage)),
                waitForSettle(flowerStage, "Align front bar"),
                conditional(() -> poseSettled && isStationaryAt(flowerStage),
                        collectFlower(contact),
                        instant(() -> scoreStatus = "Skipped flower: not aligned"))
        );
    }

    private Command collectFlower(Pose contact) {
        Path approach = Paths.line(flowerStage, contact).constant(flowerStage)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(LauncherConfig.FLOWER_APPROACH_IN_PER_SEC));
        ElapsedTime push = new ElapsedTime();
        return sequential(
                instant(() -> {
                    stepName = "Lower flower bar";
                    barDown = true;
                    intake.on();
                    flower.setPower(Math.abs(LauncherConfig.FLOWER_LOWER_POWER));
                }),
                waitMs(LauncherConfig.FLOWER_LOWER_MS),
                instant(() -> {
                    flower.setPower(0); // BRAKE; don't keep driving the mechanism into its stop
                    push.reset();
                }),
                drive("Slow flower push", approach)
                        .until(() -> push.milliseconds() >= LauncherConfig.FLOWER_APPROACH_TIMEOUT_MS),
                instant(() -> {
                    follower.stop();
                    // A timeout against an obstruction isn't evidence of a pickup.
                    flowerReached = follower.pose().distance(contact) <= LauncherConfig.PEDRO_POSITION_TOLERANCE_IN;
                }),
                waitMs(LauncherConfig.FLOWER_COLLECT_MS),
                lazy(this::clearFlower),
                conditional(() -> flowerReached && !stalled && follower.pose().distance(flowerStage) < 2.0,
                        sequential(
                                drive("Return to scoring CELL", Paths.line(flowerStage, farShot).linear(flowerStage, farShot)),
                                farVolley(true)),
                        instant(() -> scoreStatus = flowerReached ? "Flower clearance failed" : "Flower push fell short"))
        );
    }

    // Also used if the parking deadline interrupts the pickup. Back out straight before turning.
    private Command clearFlower() {
        if (!barDown) return instant(() -> {
            if (flower != null) flower.setPower(-Math.abs(LauncherConfig.FLOWER_HOLD_POWER));
        });
        Pose here = follower.pose();
        flower.setPower(0);
        Command reverse = here.y() > flowerStage.y() + 0.5
                ? drive("Back clear of flower", Paths.line(here, flowerStage).constant(flowerStage))
                : instant(follower::stop);
        return sequential(
                reverse,
                instant(() -> {
                    intake.off();
                    stepName = "Raise flower bar";
                    barDown = false; // a deadline during the lift must not repeat the full pulse
                    flower.setPower(-Math.abs(LauncherConfig.FLOWER_LOWER_POWER));
                }),
                waitMs(LauncherConfig.FLOWER_RAISE_MS),
                instant(() -> flower.setPower(-Math.abs(LauncherConfig.FLOWER_HOLD_POWER)))
        );
    }

    private Command parkFromHere() {
        Pose here = follower.pose();
        if (stalled || here == null) return instant(() -> parkStatus = "Blocked; stopped");
        // Replan from Pinpoint, never from a waypoint we skipped. Route around the HIVE.
        Path route;
        if (here.y() < laneEntry.y()) {
            route = Paths.path(
                    Paths.curve(here, poseFactory.of(24, here.y(), 0), laneEntry).constant(here),
                    Paths.line(laneEntry, park).linear(here, park, 0.6));
        } else if (here.x() > 32) {
            route = scoringSidePark(here, park);
        } else {
            route = Paths.line(here, park).linear(here, park, 0.7);
        }
        return sequential(
                drive("Park in red A5", route),
                waitForSettle(park, "Settle in A5"),
                instant(() -> {
                    follower.stop();
                    parkStatus = poseSettled ? "Reached" : stalled ? "Stalled" : "Not settled";
                    stepName = "Finished";
                })
        );
    }

    // The original direct route. Partner-specific autos can change this leg without copying scoring.
    protected Path scoringSidePark(Pose here, Pose target) {
        return Paths.curve(here, poseFactory.of(40, 114, 0), poseFactory.of(18, 114, 0), target)
                .linear(here, target, 0.7);
    }

    // ---- Hardware updates and driving ----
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

    // Pedro handles path following and completion. Add labels and a watchdog only while driving.
    private Command drive(String label, Path path) {
        return sequential(
                instant(() -> {
                    stepCounter++;
                    stepName = label;
                    holdTarget = null;
                    progressSegment = -1;
                    remainingAtCheckpoint = Double.POSITIVE_INFINITY;
                    progressTimer.reset();
                }),
                follow(follower, path).setExecute(this::checkProgress)
        );
    }

    private void checkProgress() {
        double remaining = follower.remainingDistance();
        // Pedro's remaining distance resets at each segment in a chain.
        if (progressSegment != follower.pathIndex() || remainingAtCheckpoint - remaining >= MIN_PROGRESS_IN) {
            progressSegment = follower.pathIndex();
            remainingAtCheckpoint = remaining;
            progressTimer.reset();
        } else if (progressTimer.seconds() >= NO_PROGRESS_SECONDS) {
            stalled = true;
            follower.stop();
        }
    }

    private boolean isStationaryAt(Pose target) {
        Pose now = follower.pose();
        if (now == null) return false;
        Velocity velocity = follower.velocity();
        double headingError = Math.abs(Angle.error(now.heading(), target.heading()));
        return now.distance(target) <= LauncherConfig.PEDRO_POSITION_TOLERANCE_IN
                && headingError <= Math.toRadians(LauncherConfig.PEDRO_HEADING_TOLERANCE_DEG)
                && velocity.linSpeed() <= LauncherConfig.PEDRO_SETTLE_SPEED_IN_PER_SEC
                && Math.abs(Math.toDegrees(velocity.omega)) <= LauncherConfig.PEDRO_SETTLE_TURN_DEG_PER_SEC;
    }

    // Pedro keeps holding. This only decides whether it is safe to feed or report arrival.
    private Command waitForSettle(Pose target, String label) {
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime stable = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = label;
                    poseSettled = false;
                    holdTarget = target;
                    if (!stalled) follower.hold(target);
                    timeout.reset();
                    stable.reset();
                })
                .setDone(() -> {
                    if (stalled) return true;
                    if (!isStationaryAt(target)) {
                        stable.reset();
                    } else if (stable.milliseconds() >= LauncherConfig.PEDRO_SETTLE_MS) {
                        poseSettled = true;
                    }
                    return poseSettled || timeout.milliseconds() >= LauncherConfig.PEDRO_HEADING_TIMEOUT_MS;
                });
    }

    // ---- Shooting ----
    private Command scanAudience() {
        // A missed tag (glare or a disconnected camera) must not prevent a timed shot.
        ElapsedTime scanTimer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(scanTimer::reset)
                .setDone(() -> vision.isHiveTipped(RobotConstants.TAG_RED_AUDIENCE_MIN,
                        RobotConstants.TAG_RED_AUDIENCE_MAX)
                        || scanTimer.seconds() >= LauncherConfig.SCAN_TIME);
    }

    private Command farVolley(boolean returning) {
        return sequential(
                waitForSettle(farShot, returning ? "Align flower shot" : "Align garden shot"),
                scanScoringCell(returning),
                lazy(() -> {
                    if (!poseSettled || !isStationaryAt(farShot)) {
                        return instant(() -> scoreStatus = "Far shot skipped: not settled");
                    }
                    if (scoringSecondsLeft() < LauncherConfig.PEDRO_FEED_SECONDS) {
                        return instant(() -> scoreStatus = "Not enough time for full feed");
                    }
                    // Garden retains the timed glare fallback. The last shot needs fresh evidence.
                    if (returning && !matchesReference()) {
                        return instant(() -> scoreStatus = "Flower shot skipped: CELL not verified");
                    }
                    if (!returning) farReferenceTy = farTy;
                    return sequential(feedBalls(), instant(() -> {
                        if (!returning) gardenFed = true;
                        scoreStatus = returning ? "Both far loads fed; tip unconfirmed" : "Garden fed";
                    }));
                })
        );
    }

    // Same pose and camera tilt both times. Similar elevation is a proxy for the CELL
    // still being up, not a tip sensor. Don't use an audience tag or stale aim history.
    private boolean matchesReference() {
        return Math.abs(farTy - farReferenceTy) <= LauncherConfig.PEDRO_FAR_TY_TOLERANCE_DEG;
    }

    private Command scanScoringCell(boolean returning) {
        ElapsedTime timer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Scan scoring tags 30-33";
                    farTy = Double.NaN;
                    timer.reset();
                })
                .setDone(() -> {
                    if (!poseSettled || !isStationaryAt(farShot)) return true;
                    farTy = vision.cellElevationDegrees(RobotConstants.TAG_RED_SCORING_MIN,
                            RobotConstants.TAG_RED_SCORING_MAX);
                    return (returning ? matchesReference() : Double.isFinite(farTy))
                            || timer.seconds() >= LauncherConfig.PEDRO_FAR_SCAN_SEC;
                });
    }

    private Command feedBalls() {
        ElapsedTime shootTimer = new ElapsedTime();
        return new CommandBuilder()
                .setStart(() -> {
                    stepName = "Shooting";
                    launcher.feed();
                    intake.on();
                    shootTimer.reset();
                })
                .setDone(() -> shootTimer.seconds() >= LauncherConfig.PEDRO_FEED_SECONDS)
                .setEnd(endCondition -> {
                    launcher.retractFeeder();
                    intake.off();
                });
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
