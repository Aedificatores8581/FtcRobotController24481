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

@Autonomous(name = "Blue Audience Pedro", group = "autotest")
@Disabled
public class BlueAudiencePedro extends PedroAutoBase {

    private final Pose start = poseFactory.of(82.4678, 8.1951, 90);
    private final Pose path1 = poseFactory.of(82.352, 22.8042, 90.4541);
    private final Pose point2 = poseFactory.of(96.2971, 23.3243, 2.1361);
    private final Pose point3 = poseFactory.of(95.7993, 11.6641, -92.445);
    private final Pose point4 = poseFactory.of(96.6295, 23.546, -93.997);
    private final Pose point5 = poseFactory.of(82.4607, 22.8551, 2.792);
    private final Pose point6 = poseFactory.of(82.8622, 8.5992, 91.6129);
    private final Pose point7 = poseFactory.of(130.4896, 24.1915, -10.6079);
    private final Pose point7Control1 = poseFactory.of(107.434, 28.5095, 0);

    @Override
    protected Pose getStartPose() {
        return start;
    }

    @Override
    protected Command buildAutoRoutine() {
        return sequential(
                scanAndShootCommand(
                        RobotConstants.TAG_BLUE_AUDIENCE_MIN,
                        RobotConstants.TAG_BLUE_AUDIENCE_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(1, "Path 1", path1()),
                followStep(2, "Path 2", path2()),
                flowerDownCommand(true),
                followStep(3, "Path 3 (Intake)", path3()),
                flowerDownCommand(false),
                followStep(4, "Path 4", path4()),
                followStep(5, "Path 5", path5()),
                followStep(6, "Path 6", path6()),
                faceHeadingCommand(start.heading()),
                scanAndShootCommand(
                        RobotConstants.TAG_BLUE_AUDIENCE_MIN,
                        RobotConstants.TAG_BLUE_AUDIENCE_MAX,
                        LauncherConfig.SCAN_TIME
                ),
                followStep(7, "Path 7 (Park)", path7())
        );
    }

    public Path path1() { return Paths.line(start, path1).tangent(); }
    public Path path2() { return Paths.line(path1, point2).tangent(); }
    public Path path3() { return Paths.line(point2, point3).tangent(); }
    public Path path4() { return Paths.line(point3, point4).reverseTangent(); }
    public Path path5() { return Paths.line(point4, point5).reverseTangent(); }
    public Path path6() { return Paths.line(point5, point6).reverseTangent(); }
    public Path path7() { return Paths.curve(point6, point7Control1, point7).tangent(); }
}
