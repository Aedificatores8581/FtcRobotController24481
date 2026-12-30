package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Ethan's auto aim: turn to the tag, and only nudge forward/back a little (never more than
 * NUDGE_MAX_TRAVEL_IN from where the aim started). The flywheel speed covers the rest.
 */
@Config
public class EthanVision extends Vision {

    // Turn (Ethan's SubTeleOpBase values)
    public static double YAW_GAIN = 0.03;
    public static double ROTATION_VELOCITY_GAIN = 0.08;
    public static double MAX_TURN = 0.30;
    public static double YAW_TOL_DEG = 2.5;

    // Small forward/back nudge
    public static double SHOT_DISTANCE_IN = 63.5;
    public static double DISTANCE_TOL_IN = 4.0;
    public static double NUDGE_P = 0.06;
    public static double NUDGE_MAX_POWER = 0.20;
    public static double NUDGE_MAX_TRAVEL_IN = 6.0;

    public static double VELOCITY_TOL = 41;

    private final Supplier<Pose> robotPose;
    private final DoubleSupplier launcherTarget;

    private Pose anchor;
    private boolean nudgeUsedUp;
    private boolean yawAligned;
    private boolean locked;
    private double forward;
    private double turn;

    public EthanVision(HardwareMap hardwareMap, Telemetry telemetry,
                       Supplier<Pose> robotPose, DoubleSupplier launcherTarget) {
        super(hardwareMap, telemetry);
        this.robotPose = robotPose;
        this.launcherTarget = launcherTarget;
    }

    @Override
    public void resetPythonAimPid() {
        super.resetPythonAimPid();
        anchor = null;
        nudgeUsedUp = false;
        yawAligned = false;
        locked = false;
        forward = 0;
        turn = 0;
    }

    @Override
    public void updatePythonAim(double angularVelRadPerSec, double launcherVel,
                                double unusedTargetVel, double unusedTolerance) {
        yawAligned = false;
        locked = false;
        forward = 0;
        turn = 0;
        if (!hasPythonTarget()) return;

        double yawError = getPythonTx();
        yawAligned = Math.abs(yawError) <= YAW_TOL_DEG;
        if (!yawAligned) {
            // + = counterclockwise, matching Pedro
            turn = clip(-yawError * YAW_GAIN - angularVelRadPerSec * ROTATION_VELOCITY_GAIN, MAX_TURN);
        }

        Pose now = robotPose.get();
        if (anchor == null) anchor = now;
        if (now != null && anchor != null
                && Math.hypot(now.x() - anchor.x(), now.y() - anchor.y()) >= NUDGE_MAX_TRAVEL_IN) {
            nudgeUsedUp = true;
        }
        double distanceError = getPythonRangeInches() - SHOT_DISTANCE_IN; // + = too far
        if (!nudgeUsedUp && Math.abs(distanceError) > DISTANCE_TOL_IN) {
            forward = clip(distanceError * NUDGE_P, NUDGE_MAX_POWER);
        }

        locked = yawAligned && forward == 0
                && Math.abs(launcherVel - launcherTarget.getAsDouble()) <= VELOCITY_TOL;
    }

    @Override
    public void updatePythonInputs(double headingDeg, double launcherVel, double unusedTargetVel,
                                   double angularVelRadPerSec, double fwdVelInPerSec,
                                   double leftVelInPerSec, boolean autoAimActive,
                                   boolean aimLocked, int ballCount) {
        super.updatePythonInputs(headingDeg, launcherVel, launcherTarget.getAsDouble(),
                angularVelRadPerSec, fwdVelInPerSec, leftVelInPerSec,
                autoAimActive, aimLocked, ballCount);
    }

    @Override
    public double getAutoAimForward() {
        return forward;
    }

    @Override
    public double getAutoAimTurn() {
        return turn;
    }

    @Override
    public boolean isPythonYawAligned() {
        return yawAligned;
    }

    @Override
    public boolean isAutoAimLocked() {
        return locked;
    }

    private static double clip(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
