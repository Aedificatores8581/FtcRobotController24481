package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red Audience Pedro", group = "autotest")
public class RedAudiencePedro extends LinearOpMode {

    private Follower follower;
    private Launcher launcher;
    private Intake intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.4703, 8.4734, 90);
    private final Pose path1 = poseFactory.of(55.4259, 35.6201, 90.0937);
    private final Pose point2 = poseFactory.of(9.2449, 36.3079, 179.1468);
    private final Pose point3 = poseFactory.of(7.7856, 8.3322, -92.986);
    private final Pose point4 = poseFactory.of(55.8809, 7.9587, -0.4449);
    private final Pose point5 = poseFactory.of(56.0329, 9.6481, 90);
    private final Pose point6 = poseFactory.of(56.8534, 35.7573, 88.2);
    private final Pose point7 = poseFactory.of(26.1734, 36.7492, 178.1483);
    private final Pose point8 = poseFactory.of(22.937, 98.5705, 92.9967);
    private final Pose point9 = poseFactory.of(1.9873, 99.0138, 178.7878);

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9())
        );
    }

    private void shoot() {
        launcher.spinUp(); // does nothing if it's already spinning
        while (opModeIsActive() && launcher.spinSeconds() < LauncherConfig.SPINUP_SECONDS) {
            follower.update();
            launcher.update();
        }

        launcher.feed(); // opens the gate
        intake.on();     // intake + transfer push the balls into the flywheel
        
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < (LauncherConfig.SHOOT_TIME * 1000)) {
            follower.update();
            launcher.update();
        }

        launcher.stopFlywheel();
        launcher.retractFeeder();
        intake.off();
    }

    @Override
    public void runOpMode() {
        DcMotorEx flower = hardwareMap.get(DcMotorEx.class, RobotConstants.FLOWER_MOTOR);
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher = new Launcher(hardwareMap, telemetry);
        launcher.init();
        // launcher.useAutoValues(); // not in this master branch's Launcher
        
        intake = new Intake(hardwareMap, telemetry);
        intake.init();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        
        shoot(); // Shoot ball at the very start before paths begin

        schedule(autoRoutine());
        boolean path5Fired = false;

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            launcher.update();
            intake.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
                
                // Shoot ball after the 5th path (pathIndex == 4 because it starts at 0, or after path5 completes)
                if (follower.pathIndex() == 5 && !path5Fired) {
                    shoot();
                    path5Fired = true;
                }
            }

            telemetry.update();
        }
    }

    public Path path1() { return Paths.line(start, path1).tangent(); }
    public Path path2() { return Paths.line(path1, point2).tangent(); }
    public Path path3() { return Paths.line(point2, point3).tangent(); }
    public Path path4() { return Paths.line(point3, point4).tangent(); }
    public Path path5() { return Paths.line(point4, point5).constant(point5); }
    public Path path6() { return Paths.line(point5, point6).tangent(); }
    public Path path7() { return Paths.line(point6, point7).tangent(); }
    public Path path8() { return Paths.line(point7, point8).tangent(); }
    public Path path9() { return Paths.line(point8, point9).tangent(); }
}
