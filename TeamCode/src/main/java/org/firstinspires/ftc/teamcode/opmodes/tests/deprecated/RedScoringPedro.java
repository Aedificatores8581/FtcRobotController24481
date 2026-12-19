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

@Autonomous(name = "Red Scoring Pedro", group = "autotest")
@Disabled
public class RedScoringPedro extends PedroAutoBase {

    // Top wall (y ~ 134) facing -Y (-90 deg) toward the center HIVE.
    private final Pose start = poseFactory.of(59.1319, 133.6658, -90);
    private final Pose path1 = poseFactory.of(59.1943, 122.9371, -89.6665);
    private final Pose point2 = poseFactory.of(59.1271, 114.0205, -90.4319);
    private final Pose point3 = poseFactory.of(43.2648, 112.8753, -175.8704);
    private final Pose point4 = poseFactory.of(44.9048, 130.1246, 84.5687);
    private final Pose point5 = poseFactory.of(44.2284, 113.1789, 87.7142);
    private final Pose point6 = poseFactory.of(59.3884, 114.3968, -175.4069);
    private final Pose point7 = poseFactory.of(59.2694, 133.0715, -89.6349);
    private final Pose point8 = poseFactory.of(11.2741, 121.6956, -166.6658);

    @Override
    protected Pose getStartPose() {
        return start;
    }

    @Override
    protected Command buildAutoRoutine() {
        return sequential(
                scanAndShootCommand(
                        RobotConstants.TAG_RED_SCORING_MIN,
                        RobotConstants.TAG_RED_SCORING_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(1, "Path 1", path1()),
                followStep(2, "Path 2", path2()),
                flowerDownCommand(true),
                followStep(3, "Path 3 (Intake)", path3()),
                followStep(4, "Path 4 (Intake)", path4()),
                flowerDownCommand(false),
                followStep(5, "Path 5", path5()),
                followStep(6, "Path 6", path6()),
                followStep(7, "Path 7", path7()),
                faceHeadingCommand(start.heading()),
                scanAndShootCommand(
                        RobotConstants.TAG_RED_SCORING_MIN,
                        RobotConstants.TAG_RED_SCORING_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(8, "Path 8 (Park)", path8())
        );
    }

    public Path path1() { return Paths.line(start, path1).tangent(); }
    public Path path2() { return Paths.line(path1, point2).tangent(); }
    public Path path3() { return Paths.line(point2, point3).tangent(); }
    public Path path4() { return Paths.line(point3, point4).tangent(); }
    public Path path5() { return Paths.line(point4, point5).reverseTangent(); }
    public Path path6() { return Paths.line(point5, point6).reverseTangent(); }
    public Path path7() { return Paths.line(point6, point7).reverseTangent(); }
    public Path path8() { return Paths.line(point7, point8).tangent(); }
}
