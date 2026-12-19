package org.firstinspires.ftc.teamcode.opmodes.tests.deprecated;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "Blue Scoring Pedro", group = "autotest")
@Disabled
public class BlueScoringPedro extends PedroAutoBase {

    // Top wall (y ~ 139) facing -Y (-90 deg) toward the center HIVE.
    private final Pose start = poseFactory.of(83.083, 138.9036, -90);
    private final Pose path1 = poseFactory.of(83.1958, 133.1299, -88.8804);
    private final Pose point2 = poseFactory.of(134.1452, 133.1376, 90.2181);
    private final Pose point2Control1 = poseFactory.of(134.3111, 89.5521, 0);
    private final Pose point3 = poseFactory.of(83.2734, 133.125, -39.8777);
    private final Pose point3Control1 = poseFactory.of(134.8593, 90.0267, 0);
    private final Pose point4 = poseFactory.of(83.3152, 129.1447, -89.3978);
    private final Pose point5 = poseFactory.of(131.2921, 49.9563, -86.7091);
    private final Pose point5Control1 = poseFactory.of(129.9511, 73.2787, 0);

    @Override
    protected Pose getStartPose() {
        return start;
    }

    @Override
    protected Command buildAutoRoutine() {
        return sequential(
                scanAndShootCommand(
                        RobotConstants.TAG_BLUE_SCORING_MIN,
                        RobotConstants.TAG_BLUE_SCORING_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                flowerDownCommand(true),
                followStep(1, "Path 1 (Intake)", path1()),
                followStep(2, "Path 2 (Intake)", path2()),
                flowerDownCommand(false),
                followStep(3, "Path 3", path3()),
                faceHeadingCommand(start.heading()),
                scanAndShootCommand(
                        RobotConstants.TAG_BLUE_SCORING_MIN,
                        RobotConstants.TAG_BLUE_SCORING_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(4, "Path 4", path4()),
                followStep(5, "Path 5 (Park)", path5())
        );
    }

    public Path path1() { return Paths.line(start, path1).tangent(); }
    public Path path2() { return Paths.curve(path1, point2Control1, point2).tangent(); }
    public Path path3() { return Paths.curve(point2, point3Control1, point3).reverseTangent(); }
    public Path path4() { return Paths.line(point3, point4).tangent(); }
    public Path path5() { return Paths.curve(point4, point5Control1, point5).tangent(); }
}
