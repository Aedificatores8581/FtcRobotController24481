package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

import java.util.function.DoubleSupplier;

/**
 * Ethan's flywheel control from SubTeleOpBase (LauncherCal branch): our 1920 by default,
 * held with voltage-compensated feedforward + P, full power while far below the target.
 */
@Config
public class EthanLauncher extends Launcher {

    // false = always shoot at our TARGET_VELOCITY (1920). true = velocity = M * distanceInches + B
    public static boolean DISTANCE_BASED_SPEED = false;
    public static double M = 13;
    public static double B = 1050;
    public static double FALLBACK_VELOCITY = LauncherConfig.TARGET_VELOCITY; // no tag in view
    public static int MAX_LOOPS_SINCE_TARGET = 30;

    public static double KS = 0.35;
    public static double KV = 0.00465;
    public static double KP = 0.0064;
    public static double BANG_BANG_THRESHOLD = 250.0;
    public static double MAX_BRAKE_POWER = 0.25;

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private final DoubleSupplier distanceInches; // 0 = no tag in view

    private DcMotorEx flywheel;
    private VoltageSensor battery;

    private boolean spinning = false;
    private final com.qualcomm.robotcore.util.ElapsedTime spinTimer =
            new com.qualcomm.robotcore.util.ElapsedTime();
    private double targetVelocity = FALLBACK_VELOCITY;
    private int loopsSinceTarget = 0;

    public EthanLauncher(HardwareMap hardwareMap, Telemetry telemetry, DoubleSupplier distanceInches) {
        super(hardwareMap, telemetry);
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.distanceInches = distanceInches;
    }

    @Override
    public void init() {
        super.init();
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.LAUNCHER_MOTOR);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void update() {
        double distance = distanceInches.getAsDouble();
        if (!DISTANCE_BASED_SPEED) {
            targetVelocity = LauncherConfig.TARGET_VELOCITY;
        } else if (distance > 0) {
            loopsSinceTarget = 0;
            targetVelocity = M * distance + B;
        } else if (++loopsSinceTarget > MAX_LOOPS_SINCE_TARGET) {
            targetVelocity = FALLBACK_VELOCITY;
        }
        if (spinning) drive();

        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s", getVelocity(), spinning ? targetVelocity : 0);
        telemetry.addData("Flywheel spin time", "%.1f s", spinSeconds());
    }

    private void drive() {
        double error = targetVelocity - getVelocity();
        if (error > BANG_BANG_THRESHOLD) {
            flywheel.setPower(1.0);
            return;
        }
        double volts = KS + KV * targetVelocity + KP * error;
        flywheel.setPower(Range.clip(volts / battery.getVoltage(), -MAX_BRAKE_POWER, 1.0));
    }

    @Override
    public void spinUp() {
        if (spinning) return;
        spinning = true;
        spinTimer.reset();
        drive();
    }

    @Override
    public void stopFlywheel() {
        spinning = false;
        flywheel.setPower(0);
    }

    @Override
    public void reverse(double power) {
        spinning = false;
        flywheel.setPower(-Math.abs(power));
    }

    @Override
    public double spinSeconds() {
        return spinning ? spinTimer.seconds() : 0;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }
}
