package org.firstinspires.ftc.teamcode.opmodes.tests;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RobotConstants;
@TeleOp(name = "Pinpoint Telemetry Test", group = "Tests")
public class odotest extends LinearOpMode {
    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,
                RobotConstants.PINPOINT);
        pinpoint.setOffsets(RobotConstants.PINPOINT_X_OFFSET_MM,
                RobotConstants.PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(RobotConstants.POD_TYPE);
        pinpoint.setEncoderDirections(RobotConstants.X_POD_DIRECTION, RobotConstants.
                Y_POD_DIRECTION);
        pinpoint.resetPosAndIMU();

                telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            telemetry.addData("X (in)", "%.2f", pose.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.1f", pose.getHeading(AngleUnit.
                    DEGREES));
            telemetry.update();
        }
    }
}