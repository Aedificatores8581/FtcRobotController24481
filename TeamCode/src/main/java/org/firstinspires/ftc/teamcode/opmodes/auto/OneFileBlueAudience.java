package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


@Autonomous(name = "OneFileBlueAudience", group = "Competition")
public class OneFileBlueAudience extends LinearOpMode {

    @Override
    public void runOpMode() {

        // my ... i think working code

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // lower spinny things
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "FL");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "BL");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "FR");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "BR");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // spinny wheel
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "launcher");
        flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocityPIDFCoefficients(34.0, 1.0, 1.0, 13.0); // P, I, D, F

        // feeder gate, 0.3 is closed and 0.04 is open which means we start closed i think
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        feeder.setPosition(0.3);

        // intakke
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // odometry stuff
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-8.0, 1.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // camera
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
        FtcDashboard.getInstance().startCameraStream(limelight, 10);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        ElapsedTime matchTimer = new ElapsedTime();
        ElapsedTime stepTimer = new ElapsedTime();


       //STEP 1:_SPIN_UP_FLYWHEEL_it_go

        flywheel.setVelocity(1727); // spinns per second


        //SCAN FOR TIPPED HIVE should be tipped for this one

        boolean tipped = false;
        stepTimer.reset();
        while (opModeIsActive() && !tipped && stepTimer.seconds() < 8.0) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    // blue audience tags are 38 to 41, so shoudl work
                    if (tag.getFiducialId() >= 38 && tag.getFiducialId() <= 41) {
                        tipped = true;
                    }
                }
            }

            pinpoint.update();
            telemetry.addData("Step", "Scanning");
            telemetry.addData("Flywheel", "%.0f", flywheel.getVelocity());
            telemetry.update();
        }


        // leave and park
        if (opModeIsActive() && tipped && 30 - matchTimer.seconds() > 8.0) {

            // lets the flywheel spin up to spped like we talked about before
            stepTimer.reset();
            while (opModeIsActive() && Math.abs(flywheel.getVelocity() - 1727) >= 50
                    && stepTimer.seconds() < 2.0) {
                pinpoint.update();
                telemetry.addData("Step", "Waiting for flywheel");
                telemetry.addData("Flywheel", "%.0f", flywheel.getVelocity());
                telemetry.update();
            }

            //open sesame
            feeder.setPosition(0.04);

            // wait 1 second
            stepTimer.reset();
            while (opModeIsActive() && stepTimer.seconds() < 1.0) {
                pinpoint.update();
                telemetry.addData("Step", "Opening gate");
                telemetry.addData("Flywheel", "%.0f", flywheel.getVelocity());
                telemetry.update();
            }

            //lets balls in
            intake.setPower(0.35);

            // pushes balls up for 3 seconds or atleas it should
            stepTimer.reset();
            while (opModeIsActive() && stepTimer.seconds() < 3.0) {
                pinpoint.update();
                telemetry.addData("Step", "Shooting");
                telemetry.addData("Flywheel", "%.0f", flywheel.getVelocity());
                telemetry.update();
            }
        }

        // shooter powers down like my pc crashes
        flywheel.setPower(0);
        feeder.setPosition(0.3);
        intake.setPower(0);


        //hit the wall

        pinpoint.update();
        double startX = pinpoint.getPosition().getX(DistanceUnit.INCH);
        double startY = pinpoint.getPosition().getY(DistanceUnit.INCH);
        stepTimer.reset();

        while (opModeIsActive() && Math.hypot(
                pinpoint.getPosition().getX(DistanceUnit.INCH) - startX,
                pinpoint.getPosition().getY(DistanceUnit.INCH) - startY) < 24
                && stepTimer.seconds() < 4.0) {
            frontLeft.setPower(0.5);
            backLeft.setPower(0.5);
            frontRight.setPower(0.5);
            backRight.setPower(0.5);

            pinpoint.update();
            telemetry.addData("Step", "Driving 24 inches");
            telemetry.update();
        }

        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        sleep(250);


        // should possibley maybe turn right

        pinpoint.update();
        stepTimer.reset();

        //  should go the right way
        while (opModeIsActive() && pinpoint.getPosition().getHeading(AngleUnit.DEGREES) > -90
                && stepTimer.seconds() < 3.0) {
            frontLeft.setPower(0.5);
            backLeft.setPower(0.5);
            frontRight.setPower(-0.5);
            backRight.setPower(-0.5);

            pinpoint.update();
            telemetry.addData("Step", "Turning to -90");
            telemetry.addData("Heading", "%.1f", pinpoint.getPosition().getHeading(AngleUnit.DEGREES));
            telemetry.update();
        }

        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        sleep(250);


        //go forwards for about 41 inches

        pinpoint.update();
        startX = pinpoint.getPosition().getX(DistanceUnit.INCH);
        startY = pinpoint.getPosition().getY(DistanceUnit.INCH);
        stepTimer.reset();

        while (opModeIsActive() && Math.hypot(
                pinpoint.getPosition().getX(DistanceUnit.INCH) - startX,
                pinpoint.getPosition().getY(DistanceUnit.INCH) - startY) < 41
                && stepTimer.seconds() < 6.0) {
            frontLeft.setPower(0.5);
            backLeft.setPower(0.5);
            frontRight.setPower(0.5);
            backRight.setPower(0.5);

            pinpoint.update();
            telemetry.addData("Step", "Driving 41 inches");
            telemetry.update();
        }

        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        limelight.stop();


        //hopefully worked
    }
}
