package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Odometry;

/**
 * Sub TeleOp (same auto aim and mechanisms) plus:
 *  - Drive assist: OdomLib velocity compensation while driving.
 *  - Defense hold: with sticks released, the robot returns to its spot and heading when pushed.
 *    While auto aiming, the Limelight controls heading and defense hold keeps the position.
 *
 * gamepad1 Y       = drive assist on/off (off also turns off defense hold)
 * gamepad1 D-pad up = defense hold on/off
 */
@Config
public abstract class SubDriveAssist extends SubTeleOpBase {

    // Position hold
    public static double HOLD_KP = 0.08;          // power per inch of error
    public static double HOLD_KD = 0.6;           // damping (power units of speed)
    public static double HOLD_MAX = 0.7;          // max power per axis while holding
    public static double HOLD_DEADBAND_IN = 0.75;
    public static double HOLD_GIVE_UP_IN = 18.0;  // pushed further than this: hold the new spot
    public static double HOLD_STALL_S = 3.0;      // full power this long: hold the new spot (protects motors)

    // Heading hold
    public static double HEADING_KP = 1.2;        // power per radian
    public static double HEADING_KD = 0.5;
    public static double HEADING_MAX = 0.6;
    public static double HEADING_DEADBAND_DEG = 1.5;

    // When to lock on after the sticks are released
    public static double SETTLE_SPEED_INPS = 4.0;
    public static double SETTLE_OMEGA_RADPS = 0.5;
    public static double SETTLE_TIMEOUT_S = 0.4;

    private Odometry.OdomLib.Tracker tracker;
    private final Odometry.OdomLib.Assist assist = new Odometry.OdomLib.Assist();
    private final Odometry.OdomLib.Btn assistButton = new Odometry.OdomLib.Btn();
    private final Odometry.OdomLib.Btn holdButton = new Odometry.OdomLib.Btn();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean holdEnabled = true;
    private boolean posLatched, headingLatched;
    private double holdX, holdY, holdH;
    private double posIdleS, yawIdleS, stallS;

    @Override
    protected void afterInit() {
        tracker = new Odometry.OdomLib.Tracker(
                hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint"));
        tracker.configure(); // pod directions and offsets from OdomConfig
    }

    @Override
    protected double[] modifyDrive(double stickAxial, double stickLateral, double stickYaw,
                                   boolean aiming, double aimYawPower) {

        double dt = Math.min(0.1, loopTimer.seconds());
        loopTimer.reset();
        tracker.update(dt);

        if (assistButton.hit(gamepad1.y)) {
            assist.enabled = !assist.enabled;
            assist.clearFallback();
            releaseHold();
        }
        if (holdButton.hit(gamepad1.dpad_up)) {
            holdEnabled = !holdEnabled;
            releaseHold();
        }

        // Assist off or bad odometry: leave the base TeleOp's powers alone.
        if (!assist.active() || tracker.fault) {
            releaseHold();
            return null;
        }

        double ax = deadband(stickAxial);
        double lat = deadband(stickLateral);
        double yaw = aiming ? aimYawPower : deadband(stickYaw);

        boolean translationIdle = ax == 0 && lat == 0;
        boolean yawIdle = !aiming && yaw == 0;

        // Don't count a defender's push as sensor drift while the sticks are released.
        assist.apply(tracker, ax, lat, yaw, !translationIdle && !aiming, dt);

        double outAx = assist.out[0];
        double outLat = assist.out[1];
        double outYaw = aiming ? aimYawPower : assist.out[2];

        // ---- Position hold ----
        if (holdEnabled && translationIdle) {
            posIdleS += dt;
            if (!posLatched && (tracker.speed() < SETTLE_SPEED_INPS || posIdleS > SETTLE_TIMEOUT_S)) {
                latchPosition();
            }
        } else {
            posLatched = false;
            posIdleS = 0;
        }

        if (posLatched) {
            double ex = holdX - tracker.x;
            double ey = holdY - tracker.y;
            double error = Math.hypot(ex, ey);

            if (error > HOLD_GIVE_UP_IN || stallS > HOLD_STALL_S) {
                latchPosition();
                ex = ey = error = 0;
            }

            // Field error -> robot frame (forward +, left +)
            double cos = Math.cos(tracker.h);
            double sin = Math.sin(tracker.h);
            double errFwd = ex * cos + ey * sin;
            double errLeft = -ex * sin + ey * cos;
            double p = error > HOLD_DEADBAND_IN ? HOLD_KP : 0;

            outAx = Odometry.OdomLib.clamp(p * errFwd - HOLD_KD * assist.measAx, -HOLD_MAX, HOLD_MAX);
            outLat = Odometry.OdomLib.clamp(-p * errLeft - HOLD_KD * assist.measLat, -HOLD_MAX, HOLD_MAX);

            boolean saturated = Math.max(Math.abs(outAx), Math.abs(outLat)) >= HOLD_MAX - 0.01;
            stallS = saturated ? stallS + dt : 0;
        }

        // ---- Heading hold ----
        if (holdEnabled && yawIdle) {
            yawIdleS += dt;
            if (!headingLatched
                    && (Math.abs(tracker.omega) < SETTLE_OMEGA_RADPS || yawIdleS > SETTLE_TIMEOUT_S)) {
                holdH = tracker.h;
                headingLatched = true;
            }
        } else {
            headingLatched = false;
            yawIdleS = 0;
        }

        if (headingLatched) {
            double err = Odometry.OdomLib.wrap(holdH - tracker.h); // CCW +
            double p = Math.abs(err) > Math.toRadians(HEADING_DEADBAND_DEG) ? HEADING_KP : 0;
            // Stick sense is clockwise +, so the proportional term is negated.
            outYaw = Odometry.OdomLib.clamp(-p * err - HEADING_KD * assist.measYaw, -HEADING_MAX, HEADING_MAX);
        }

        return Odometry.OdomLib.mix(outAx, outLat, outYaw, Odometry.OdomConfig.NORMALIZE_DRIVE_POWERS);
    }

    @Override
    protected void addExtraTelemetry() {
        telemetry.addData("Drive Assist", assist.active() ? "ON" : "OFF");
        telemetry.addData("Defense Hold",
                !holdEnabled ? "OFF" : posLatched ? "LOCKED" : "ON");
        telemetry.addData("Odometry", tracker.faultText);
        if (posLatched) {
            telemetry.addData("Hold error (in)", "%.1f",
                    Math.hypot(holdX - tracker.x, holdY - tracker.y));
        }
    }

    private void latchPosition() {
        holdX = tracker.x;
        holdY = tracker.y;
        posLatched = true;
        stallS = 0;
    }

    private void releaseHold() {
        posLatched = false;
        headingLatched = false;
        posIdleS = yawIdleS = stallS = 0;
    }

    private static double deadband(double v) {
        return Math.abs(v) < Odometry.OdomConfig.CMD_DEADBAND ? 0 : v;
    }
}
