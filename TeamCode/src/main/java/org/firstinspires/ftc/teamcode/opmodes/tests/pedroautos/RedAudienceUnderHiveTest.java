package org.firstinspires.ftc.teamcode.opmodes.tests.pedroautos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;

/** Same scoring cycle as Raydens Test; leaves the scoring-wall crossing for our partner. */
@Autonomous(name = "Red Audience Under Hive Test", group = "autotest")
public class RedAudienceUnderHiveTest extends RedAudienceRaydensTest {

    @Override
    protected double parkReserveSeconds() {
        return LauncherConfig.PEDRO_UNDER_HIVE_PARK_RESERVE_SEC;
    }

    @Override
    protected Path scoringSidePark(Pose here, Pose target) {
        PoseFactory poses = PoseFactory.degrees();
        // Red frame rail: X 46–48.6, Y 50–91.4. Stay straight between the supports.
        Pose entry = poses.of(60, 106, -90);
        // Leave room for the rear corner to swing past the end of the rail.
        Pose exit = poses.of(60, 38, -90);
        Pose redLane = poses.of(23, 38, 90);

        return Paths.path(
                Paths.line(here, entry).linear(here, entry),
                Paths.line(entry, exit).constant(exit),
                // Sweep toward the audience wall before crossing left of the rail.
                Paths.curve(exit, poses.of(60, 15, 0), poses.of(23, 15, 0), redLane).tangent(),
                Paths.curve(redLane, poses.of(23, 70, 0), poses.of(10, 78, 0), target).constant(target)
        );
    }
}
