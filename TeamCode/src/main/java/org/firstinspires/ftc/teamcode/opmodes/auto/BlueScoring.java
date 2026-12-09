package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConstants;

@Autonomous(name = "BlueScoring", group = "Competition")
public class BlueScoring extends CompetitionAuto {

    @Override
    protected void runRoutine() {
        int minTag = RobotConstants.TAG_BLUE_SCORING_MIN;
        int maxTag = RobotConstants.TAG_BLUE_SCORING_MAX;

        // Shoot the four preloads before making room for the garden balls.
        if (shootIfHiveTipped(minTag, maxTag)) {
            faceGarden();
            double pickupInches = collectGardenBalls();
            if (!opModeIsActive()) return;

            returnToShootingPosition(pickupInches);
            shootIfHiveTipped(minTag, maxTag);
        }

        if (opModeIsActive()) leaveAndPark();
    }

    // leave and park, then square up on the wall
    private void leaveAndPark() {
        double p = RobotConstants.AUTO_POWER;

        driveInches(12, p);
        turnToDegrees(89, p);
        driveInches(30, p);
        turnToDegrees(4, p);
        driveInches(77, p);
        turnToDegrees(70, p);
        driveInches(10, p);
        driveSeconds(1.5, p);
        driveSeconds(0.2, -p);
    }
}
