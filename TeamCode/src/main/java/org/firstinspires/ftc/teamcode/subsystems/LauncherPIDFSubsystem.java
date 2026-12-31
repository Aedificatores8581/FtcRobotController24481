package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

@Config
public class LauncherPIDFSubsystem {

    // =========================================================
    // TUNABLE GAINS & PARAMETERS (FTC Dashboard)
    // =========================================================

    public static double kS = 0.35; // Volts to overcome static friction
    public static double kV = 0.00465; // Volts per tick/sec
    public static double kP = 0.05; // Proportional recovery gain (Volts per tick/sec error)
    public static double BANG_BANG_THRESHOLD = 250.0; // Ticks/sec error threshold for 100% spin-up power
    public static double MAX_BRAKE_POWER = 0.25; // Max reverse power to decelerate (0.0 to 0.5)
    public static double DEFAULT_VELOCITY_TOLERANCE = 41.0;
    public static double LAUNCHING_SPEED_INCREASE = 40;

    // =========================================================
    // HARDWARE & STATE
    // =========================================================

    private final DcMotorEx launcherMotor;
    private final VoltageSensor batteryVoltageSensor;

    private boolean active = true;
    private double targetVelocity = 0.0;
    private double lastPower = 0.0;

    private boolean CurrentlyLaunching = false;

    public LauncherPIDFSubsystem(HardwareMap hardwareMap, VoltageSensor batteryVoltageSensor) {
        this(hardwareMap, "launcher", batteryVoltageSensor);
    }

    public LauncherPIDFSubsystem(
            HardwareMap hardwareMap,
            String motorDeviceName,
            VoltageSensor batteryVoltageSensor
    ) {
        this.launcherMotor = hardwareMap.get(DcMotorEx.class, motorDeviceName);
        this.batteryVoltageSensor = batteryVoltageSensor;

        launcherMotor.setDirection(DcMotor.Direction.REVERSE);
        // Bypass slow internal REV PIDF for instant voltage control
        launcherMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT (Coast) prevents energy loss and jerky deceleration when dropping RPM
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // =========================================================
    // COMMANDS & CONTROL LOOP
    // =========================================================

    public void setActive(boolean active) {
        this.active = active;
    }

    public boolean isActive() {
        return active;
    }

    public void toggleActive() {
        active = !active;
    }

    public void setTargetVelocity(double targetVelocity) {
        this.targetVelocity = targetVelocity;
    }

    public void isOpen(boolean feederOpen) {
        CurrentlyLaunching = feederOpen;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getEffectiveTargetVelocity() {
        return active ? targetVelocity : 0.0;
    }

    public double getCurrentVelocity() {
        return launcherMotor.getVelocity();
    }

    public double getVelocityError() {
        return getEffectiveTargetVelocity() - getCurrentVelocity();
    }

    public double getLastPower() {
        return lastPower;
    }

    public boolean isReady() {
        return isReady(DEFAULT_VELOCITY_TOLERANCE);
    }

    public boolean isReady(double tolerance) {
        double effectiveTarget = getEffectiveTargetVelocity();
        if (!active || effectiveTarget <= 0.0) {
            return false;
        }
        return Math.abs(getCurrentVelocity() - effectiveTarget) <= tolerance;
    }

    /**
     * Runs one control loop update for the launcher.
     *
     * @param manualReverseOverride true when a manual reverse override (such as gamepad2.left_bumper) is held
     */
    public void update(boolean manualReverseOverride) {
        double effectiveTarget = getEffectiveTargetVelocity();

        if (CurrentlyLaunching) { //if launching, set velocity this much higher
            effectiveTarget += LAUNCHING_SPEED_INCREASE;
        }

        double power;

        if (manualReverseOverride) {
            power = -1.0;
        } else if (effectiveTarget <= 0.0) {
            // Coast down naturally when off or target is zero
            power = 0.0;
        } else {
            double currentVel = getCurrentVelocity();

            double error = effectiveTarget - currentVel;

            if (error > BANG_BANG_THRESHOLD) {
                // Full 100% power for rapid spin-up
                power = 1.0;
            } else {
                // Voltage-compensated Feedforward + Proportional feedback
                double ffVolts = (kS * Math.signum(effectiveTarget)) + (kV * effectiveTarget);
                double fbVolts = kP * error;
                double voltage = Math.max(0.1, batteryVoltageSensor.getVoltage());
                power = (ffVolts + fbVolts) / voltage;
                power = Range.clip(power, -MAX_BRAKE_POWER, 1.0);
            }
        }

        lastPower = power;
        launcherMotor.setPower(power);
    }

    public void stop() {
        lastPower = 0.0;
        launcherMotor.setPower(0.0);
    }
}