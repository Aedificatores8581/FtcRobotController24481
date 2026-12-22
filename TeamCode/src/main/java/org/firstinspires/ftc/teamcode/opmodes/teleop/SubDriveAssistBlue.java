package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Drive Assist - Blue", group = "DriveAssist")
public class SubDriveAssistBlue extends SubDriveAssist {

    @Override
    protected int getAlliance() {
        return ALLIANCE_BLUE;
    }
}
