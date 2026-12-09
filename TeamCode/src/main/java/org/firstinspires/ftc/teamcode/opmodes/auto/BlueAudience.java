package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Autonomous(name = "BlueAudience", group = "Competition")
public class BlueAudience extends CompetitionAuto {

    @Override
    protected void runRoutine() {
        int minTag = RobotConstants.TAG_BLUE_AUDIENCE_MIN;
        int maxTag = RobotConstants.TAG_BLUE_AUDIENCE_MAX;
        // Wait for our partner to tip the hive before shooting the preloads.
        if (scanForTip(minTag, maxTag, LauncherConfig.LONG_SCAN_TIME)) {
            shoot();
            if (hasTimeForRightGarden()) {
                faceGardenRight();
                double pickupInches = collectGardenBalls();
                if (!opModeIsActive()) return;

                returnToShootingPosition(pickupInches);
                shootGardenLoadIfTime(minTag, maxTag);
            }
        }

        if (opModeIsActive()) leaveAndPark();
    }

    private void leaveAndPark() {
        double p = RobotConstants.AUTO_POWER;

        driveInches(24, p);
        turnToDegrees(-90, p);
        driveInches(41, p);
    }
}
