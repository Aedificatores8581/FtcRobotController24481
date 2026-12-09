package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Autonomous(name = "RedScoring", group = "Competition")
public class RedScoring extends CompetitionAuto {

    @Override
    protected void runRoutine() {
        int minTag = RobotConstants.TAG_RED_SCORING_MIN;
        int maxTag = RobotConstants.TAG_RED_SCORING_MAX;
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
