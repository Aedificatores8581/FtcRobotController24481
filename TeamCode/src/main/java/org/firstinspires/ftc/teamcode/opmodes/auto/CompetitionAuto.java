package org.firstinspires.ftc.teamcode.opmodes.auto;

/** Match routines keep the flywheel at target velocity from START through parking. */
public abstract class CompetitionAuto extends AutoBase {
    @Override
    protected void onAutoStart() {
        robot.launcher.spinUp();
    }
}
