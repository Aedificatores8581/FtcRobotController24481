package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Drive Assist - Red", group = "DriveAssist")
public class SubDriveAssistRed extends SubDriveAssist {

    @Override
    protected int getAlliance() {
        return ALLIANCE_RED;
    }
}
