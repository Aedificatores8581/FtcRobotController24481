package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
@TeleOp(name = "Flower Only", group = "Test")
public class FlowerOnly extends LinearOpMode {
    private DcMotorEx flower;
    public int FlowerPosition = 0;

    public double flowerpower = 0.5;

    private boolean active = false;

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        flower = hardwareMap.get(DcMotorEx.class, "flower");
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flower.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flower.setTargetPosition(0);
        flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        telemetry.addLine("Flower Only Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            flower.setPower(flowerpower);


            if (gamepad1.aWasPressed()) {
                active = !active;
            }

            if (active) {
                FlowerPosition = 185;
            } else {
                FlowerPosition = 0;
            }

            flower.setTargetPosition(FlowerPosition);
            flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);


            telemetry.addData("Flower Positino", flower.getCurrentPosition());
            telemetry.addData("Target Position", flower.getTargetPosition());
            telemetry.addData("Flower Current (mA)", flower.getCurrent(CurrentUnit.MILLIAMPS));
            telemetry.update();
        }
    }
}