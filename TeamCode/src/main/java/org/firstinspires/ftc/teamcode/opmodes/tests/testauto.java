package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.LauncherConfig;
//wait to start

@Autonomous(name = "testauto", group = "Test")
public class testauto extends LinearOpMode {

    private DcMotor FL, FR, BL, BR;
    private DcMotorEx launcher,intake,transfer,flower;
    private Servo lightRight,lightLeft, limelightservo, feeder;

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;

    public static PIDFCoefficients Pidf =
            new PIDFCoefficients(35, 1, 2.5, 13);



    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized");
        hardWareMap();
        waitForStart();
        if(opModeIsActive()) {
            //make  the robots fl and fr go forward for 5 seconds at 0.25 speed
            FL.setPower(0.25);
            FR.setPower(0.25);
            sleep(5000);
            FL.setPower(0);
            FR.setPower(0);

        }

    }



    private void hardWareMap() {
        FL = hardwareMap.get(DcMotor.class, RobotConstants.FRONT_LEFT_MOTOR);
        FR = hardwareMap.get(DcMotor.class, RobotConstants.FRONT_RIGHT_MOTOR);
        BL = hardwareMap.get(DcMotor.class, RobotConstants.BACK_LEFT_MOTOR);
        BR = hardwareMap.get(DcMotor.class, RobotConstants.BACK_RIGHT_MOTOR);
        //subsystem maping
        launcher = hardwareMap.get(DcMotorEx.class, RobotConstants.LAUNCHER_MOTOR);
        intake = hardwareMap.get(DcMotorEx.class, RobotConstants.INTAKE_MOTOR);
        transfer = hardwareMap.get(DcMotorEx.class, RobotConstants.TRANSFER_MOTOR);
        flower = hardwareMap.get(DcMotorEx.class, RobotConstants.FLOWER_MOTOR);
        //servo mapping
        lightRight = hardwareMap.get(Servo.class, RobotConstants.LIGHT_RIGHT_SERVO);
        lightLeft = hardwareMap.get(Servo.class, RobotConstants.LIGHT_LEFT_SERVO);
        limelightservo = hardwareMap.get(Servo.class, RobotConstants.LIME_LITE_SERVO);
        feeder = hardwareMap.get(Servo.class, RobotConstants.FEEDER_SERVO);
        //sensor mapping
        limelight = hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT);

        //directions of motors
        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Pidf);

        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //pinpoint
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.resetPosAndIMU();
        //limelight
        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);
        limelight.start();

    }
}