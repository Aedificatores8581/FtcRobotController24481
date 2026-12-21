package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-aim that only targets BLUE AprilTag clusters (Limelight pipeline 3). */
@TeleOp(name = "Suub TeleOp Blue", group = "Sub")
public class SubTeleOpBlue extends SubTeleOpBase {

    @Override
    protected int getAlliance() {
        return ALLIANCE_BLUE;
    }
}