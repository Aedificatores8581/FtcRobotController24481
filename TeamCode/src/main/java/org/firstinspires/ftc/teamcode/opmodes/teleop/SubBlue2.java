package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-aim that only targets BLUE AprilTag clusters (Limelight pipeline 3). */
@TeleOp(name = "Sub2 TeleOp Blue", group = "Main")
public class SubBlue2 extends Sub2 {

    @Override
    protected int getAlliance() {
        return ALLIANCE_BLUE;
    }
}