package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-aim that only targets RED AprilTag clusters (Limelight pipeline 3). */
@TeleOp(name = "Sub TeleOp Red", group = "Sub")
public class SubTeleOpRed extends SubTeleOpBase {

    @Override
    protected int getAlliance() {
        return ALLIANCE_RED;
    }
}