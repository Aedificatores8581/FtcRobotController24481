package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "Red Audience Pedro", group = "autotest")
public class RedAudiencePedro extends PedroAutoBase {

    private final Pose start = poseFactory.of(59.1605, 8.1658, 90);
    private final Pose path1 = poseFactory.of(59.0928, 20.8309, 90.306);
    private final Pose point2 = poseFactory.of(33.7542, 23.0476, 95.2848);
    private final Pose point2Control1 = poseFactory.of(30.7509, 55.5162, 0);
    private final Pose point3 = poseFactory.of(11.2863, 23.3741, -0.8328);
    private final Pose point4 = poseFactory.of(9.1841, 9.0895, -98.3722);
    private final Pose point5 = poseFactory.of(11.5211, 24.518, -98.6135);
    private final Pose point6 = poseFactory.of(34.6726, 22.2915, 174.5067);
    private final Pose point7 = poseFactory.of(59.6137, 20.7889, 129.5248);
    private final Pose point7Control1 = poseFactory.of(30.7277, 55.7995, 0);
    private final Pose point8 = poseFactory.of(59.197, 8.2437, 88.0972);
    private final Pose point9 = poseFactory.of(13.2058, 94.5276, 118.0585);

    @Override
    protected Pose getStartPose() {
        return start;
    }

    @Override
    protected Command buildAutoRoutine() {
        return sequential(
                scanAndShootCommand(
                        RobotConstants.TAG_RED_AUDIENCE_MIN,
                        RobotConstants.TAG_RED_AUDIENCE_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                flowerDownCommand(true),
                followStep(1, "Path 1", path1()),
                followStep(2, "Path 2", path2()),
                followStep(3, "Path 3", path3()),
                followStep(4, "Path 4 (Intake)", path4()),
                followStep(5, "Path 5", path5()),
                followStep(6, "Path 6", path6()),
                followStep(7, "Path 7", path7()),
                flowerDownCommand(false),
                followStep(8, "Path 8", path8()),
                faceHeadingCommand(start.heading()),
                scanAndShootCommand(
                        RobotConstants.TAG_RED_AUDIENCE_MIN,
                        RobotConstants.TAG_RED_AUDIENCE_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(9, "Path 9 (Park)", path9())
        );
    }

    public Path path1() { return Paths.line(start, path1).tangent(); }
    public Path path2() { return Paths.curve(path1, point2Control1, point2).reverseTangent(); }
    public Path path3() { return Paths.line(point2, point3).reverseTangent(); }
    public Path path4() { return Paths.line(point3, point4).tangent(); }
    public Path path5() { return Paths.line(point4, point5).reverseTangent(); }
    public Path path6() { return Paths.line(point5, point6).reverseTangent(); }
    public Path path7() { return Paths.curve(point6, point7Control1, point7).reverseTangent(); }
    public Path path8() { return Paths.line(point7, point8).reverseTangent(); }
    public Path path9() { return Paths.line(point8, point9).tangent(); }
}
