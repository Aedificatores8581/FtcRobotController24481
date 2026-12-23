package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.AimConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/*
 * VISION - Limelight3A: AprilTag targeting, auto-aim target, and the hive-tipped check.
 * Aim: the tags are grouped into 4 clusters (one per hive, see RobotConstants.TAG_*). The cluster
 * with the most tags in view wins (ties: closest to center). Its median tx/ty is smoothed over
 * the last few loops, and getAimTx()/getAimTy() return that. Ported from AimTestOdom.
 * Status/tx/ty/fiducial telemetry and the FTC Dashboard camera stream live here
 * (ported from the standalone LimelightTest bench OpMode).
 */
public class Vision implements Subsystem {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private Limelight3A limelight;
    private LLResult result;

    private Boolean tipped = false;
    private Servo servo;

    // Auto-aim
    private static final int SMOOTHING_WINDOW = 10;
    private static final String[] CLUSTER_NAMES =
            {"Red scoring", "Red audience", "Blue audience", "Blue scoring"};
    private final double[] txHistory = new double[SMOOTHING_WINDOW];
    private final double[] tyHistory = new double[SMOOTHING_WINDOW];
    private int historyIndex = 0;   // next slot to write
    private int historyCount = 0;
    private int selectedCluster = -1;
    private double aimTx, aimTy;    // smoothed

    // Python SnapScript auto-aim (MainTeleOpBase pipeline 3)
    public static final int ALLIANCE_RED = 1;
    public static final int ALLIANCE_BLUE = 2;
    private static final String[] PYTHON_CLUSTER_NAMES =
            {"Red scoring", "Red audience", "Blue scoring", "Blue audience"};

    private boolean pythonAutoAimEnabled = false;
    private int pythonAlliance = ALLIANCE_RED;
    private boolean pythonTargetFound = false;
    private int pythonCluster = -1;
    private double pythonTx = 0;
    private double pythonTy = 0;
    private double pythonRangeInches = 0;

    private double pythonYawError = 0;
    private double pythonAxialError = 0;
    private double pythonAutoForward = 0;
    private double pythonAutoTurn = 0;
    private boolean pythonYawAligned = false;
    private boolean pythonAxialAligned = false;
    private boolean pythonAimLocked = false;
    private boolean pythonLauncherReady = false;
    private boolean pythonAutoLaunch = false;
    private int pythonGoodReadings = 0;
    private double pythonAxialIntegral = 0;
    private double pythonPreviousAxialError = 0;
    private long pythonPreviousAxialTimeNs = 0;

    public Vision(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
    }

    @Override
    public void init() {
        limelight = hardwareMap.get(
                Limelight3A.class,
                RobotConstants.LIMELIGHT
        );
        servo = hardwareMap.get(Servo.class, RobotConstants.LIME_LITE_SERVO);
        limelight.pipelineSwitch(0);
        limelight.start();
        FtcDashboard.getInstance().startCameraStream(limelight, 10);
    }

    @Override
    public void update() {
        result = limelight.getLatestResult();
        if (pythonAutoAimEnabled) {
            servo.setPosition(AimConfig.PYTHON_SERVO_POS);
            updatePythonDetection();
        } else {
            updateAim();
        }

        // getStatus() is a blocking network call (up to 200 ms), so it is not used here.
        telemetry.addData("Limelight", "connected %b  running %b  age %d ms",
                limelight.isConnected(), limelight.isRunning(),
                result != null ? result.getStaleness() : -1);
        if (pythonAutoAimEnabled) {
            telemetry.addData("LL AutoAim", "%s  tx %.2f  range %.1f / %.1f in  locked %b",
                    getPythonClusterName(), pythonTx, pythonRangeInches,
                    AimConfig.PYTHON_AXIAL_TARGET_INCHES, pythonAimLocked);
        } else {
            telemetry.addData("Tags seen", visibleTagIds());
            if (hasTarget()) {
                telemetry.addData("Limelight tx/ty", "%.2f / %.2f", getTx(), getTy());
            }
            if (hasAimTarget()) {
                telemetry.addData("Aim", "%s  tx %.2f  ty %.2f", getAimClusterName(), aimTx, aimTy);
            }
        }
    }

    private String visibleTagIds() {
        if (!hasTarget() || result.getFiducialResults() == null) return "none";
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
            if (ids.length() > 0) ids.append(", ");
            ids.append(fr.getFiducialId());
        }
        return ids.length() > 0 ? ids.toString() : "none";
    }

    /** Tilts the Limelight. Only moves when called, so other OpModes leave the servo alone. */
    public void setServoPosition(double position) {
        servo.setPosition(position);
    }

    /** True if a tag cluster is in view. Only valid after update(). */
    public boolean hasAimTarget() {
        return selectedCluster != -1;
    }

    /** Smoothed horizontal angle to the chosen tag cluster, degrees. */
    public double getAimTx() {
        return aimTx;
    }

    /** Smoothed vertical angle to the chosen tag cluster, degrees. */
    public double getAimTy() {
        return aimTy;
    }

    public String getAimClusterName() {
        return hasAimTarget() ? CLUSTER_NAMES[selectedCluster] : "None";
    }

    private void updateAim() {
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        if (result != null && result.getFiducialResults() != null) {
            tags = result.getFiducialResults();
        }

        // Count the tags in each cluster and sum their tx.
        int[] count = new int[4];
        double[] txSum = new double[4];
        for (LLResultTypes.FiducialResult fr : tags) {
            int c = clusterOf(fr.getFiducialId());
            if (c != -1) {
                count[c]++;
                txSum[c] += fr.getTargetXDegrees();
            }
        }

        // Most tags wins. Ties go to the cluster closest to center.
        int best = -1;
        double bestOffCenter = Double.MAX_VALUE;
        for (int c = 0; c < 4; c++) {
            if (count[c] == 0) continue;
            double offCenter = Math.abs(txSum[c] / count[c]);
            if (best == -1 || count[c] > count[best]
                    || (count[c] == count[best] && offCenter < bestOffCenter)) {
                best = c;
                bestOffCenter = offCenter;
            }
        }

        if (best == -1) {
            // Lost the target: forget the history.
            selectedCluster = -1;
            historyIndex = 0;
            historyCount = 0;
            aimTx = 0;
            aimTy = 0;
            return;
        }

        if (best != selectedCluster) { // switched hives: old readings no longer apply
            historyIndex = 0;
            historyCount = 0;
        }
        selectedCluster = best;

        // Median of the chosen cluster's tags (ignores one bad tag).
        List<Double> txs = new ArrayList<>();
        List<Double> tys = new ArrayList<>();
        for (LLResultTypes.FiducialResult fr : tags) {
            if (clusterOf(fr.getFiducialId()) == best) {
                txs.add(fr.getTargetXDegrees());
                tys.add(fr.getTargetYDegrees());
            }
        }
        txHistory[historyIndex] = median(txs);
        tyHistory[historyIndex] = median(tys);
        historyIndex = (historyIndex + 1) % SMOOTHING_WINDOW;
        if (historyCount < SMOOTHING_WINDOW) historyCount++;

        // Weighted average, newest reading counts most.
        double txTotal = 0, tyTotal = 0, weightTotal = 0;
        int newest = (historyIndex - 1 + SMOOTHING_WINDOW) % SMOOTHING_WINDOW;
        for (int age = 0; age < historyCount; age++) {
            int i = (newest - age + SMOOTHING_WINDOW) % SMOOTHING_WINDOW;
            double weight = Math.pow(1.0 - AimConfig.SMOOTHING_ALPHA, age);
            txTotal += txHistory[i] * weight;
            tyTotal += tyHistory[i] * weight;
            weightTotal += weight;
        }
        aimTx = txTotal / weightTotal;
        aimTy = tyTotal / weightTotal;
    }

    /** 0 red scoring, 1 red audience, 2 blue audience, 3 blue scoring, -1 not a hive tag. */
    private static int clusterOf(int id) {
        if (id >= RobotConstants.TAG_RED_SCORING_MIN && id <= RobotConstants.TAG_RED_SCORING_MAX) return 0;
        if (id >= RobotConstants.TAG_RED_AUDIENCE_MIN && id <= RobotConstants.TAG_RED_AUDIENCE_MAX) return 1;
        if (id >= RobotConstants.TAG_BLUE_AUDIENCE_MIN && id <= RobotConstants.TAG_BLUE_AUDIENCE_MAX) return 2;
        if (id >= RobotConstants.TAG_BLUE_SCORING_MIN && id <= RobotConstants.TAG_BLUE_SCORING_MAX) return 3;
        return -1;
    }

    private static double median(List<Double> values) {
        Collections.sort(values);
        int n = values.size();
        return n % 2 == 0
                ? (values.get(n / 2 - 1) + values.get(n / 2)) / 2.0
                : values.get(n / 2);
    }

    /** A fresh, valid result. getLatestResult() keeps returning the last frame if the camera stalls. */
    public boolean hasTarget() {
        return result != null && result.isValid()
                && result.getStaleness() < AimConfig.MAX_STALENESS_MS;
    }

    public double getTx() {
        return hasTarget() ? result.getTx() : 0;
    }

    public double getTy() {
        return hasTarget() ? result.getTy() : 0;
    }

    public void setPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
    }

    /**
     * Enables MainTeleOpBase-style Python SnapScript auto-aim (pipeline 3, servo 0.15).
     * Call after init() in opmodes that use Python auto-aim and Limelight HUD inputs.
     */
    public void enablePythonAutoAim(int alliance) {
        pythonAutoAimEnabled = true;
        pythonAlliance = alliance;
        limelight.pipelineSwitch(AimConfig.PYTHON_PIPELINE);
        servo.setPosition(AimConfig.PYTHON_SERVO_POS);
        resetPythonAimPid();
    }

    public void resetPythonAimPid() {
        pythonAxialIntegral = 0;
        pythonPreviousAxialError = 0;
        pythonPreviousAxialTimeNs = 0;
        pythonGoodReadings = 0;
        pythonAimLocked = false;
        pythonAutoLaunch = false;
    }

    /** Sends the same 9 HUD/telemetry inputs to Limelight Python as MainTeleOpBase.updateLimelightHUD(). */
    public void updatePythonInputs(double headingDeg,
                                   double launcherVel,
                                   double targetLauncherVel,
                                   double angularVelRadPerSec,
                                   double fwdVelInPerSec,
                                   double leftVelInPerSec,
                                   boolean autoAimActive,
                                   boolean aimLocked,
                                   int ballCount) {
        if (limelight == null) return;
        int flags = 4;
        if (autoAimActive) flags |= 1;
        if (aimLocked) flags |= 2;

        limelight.updatePythonInputs(new double[]{
                headingDeg,                              // [0] Heading deg
                launcherVel,                             // [1] Launcher velocity
                targetLauncherVel,                       // [2] Launcher target velocity
                Math.toDegrees(angularVelRadPerSec),     // [3] Yaw velocity deg/s
                flags,                                   // [4] Status flags
                fwdVelInPerSec * 0.0254,                 // [5] Forward velocity m/s
                leftVelInPerSec * 0.0254,                // [6] Sideways velocity m/s
                pythonAlliance,                          // [7] Alliance (1 = RED, 2 = BLUE)
                Math.min(4, Math.max(0, ballCount))      // [8] Ball count
        });
    }

    private boolean pythonClusterAllowed(int cluster) {
        if (pythonAlliance == ALLIANCE_RED) {
            return cluster == 0 || cluster == 1;
        }
        if (pythonAlliance == ALLIANCE_BLUE) {
            return cluster == 2 || cluster == 3;
        }
        return cluster >= 0 && cluster < PYTHON_CLUSTER_NAMES.length;
    }

    private void updatePythonDetection() {
        pythonTargetFound = false;
        pythonCluster = -1;
        pythonTx = 0;
        pythonTy = 0;
        pythonRangeInches = 0;

        if (result == null || result.getStaleness() >= AimConfig.MAX_STALENESS_MS) {
            return;
        }
        double[] py = result.getPythonOutput();
        if (py == null || py.length < 7 || py[0] < 0.5) {
            return;
        }

        int cluster = (int) Math.round(py[3]);
        if (cluster < 0 || cluster >= PYTHON_CLUSTER_NAMES.length || !pythonClusterAllowed(cluster)) {
            return;
        }

        pythonCluster = cluster;
        pythonTargetFound = true;
        pythonTx = py[1];
        pythonTy = py[2];
        pythonRangeInches = py[5] * 39.37;
    }

    /**
     * Port of MainTeleOpBase.autoAim() outputting Pedro Follower.manual() commands:
     *   autoForward: + = drive forward toward target
     *   autoTurn:    + = turn counterclockwise (left), matching Pedro Mecanum sign
     */
    public void updatePythonAim(double angularVelRadPerSec,
                                double launcherVel,
                                double targetLauncherVel,
                                double velocityTolerance) {
        pythonYawAligned = false;
        pythonAxialAligned = false;
        pythonAimLocked = false;
        pythonAutoLaunch = false;
        pythonAutoForward = 0;
        pythonAutoTurn = 0;
        pythonYawError = 0;
        pythonAxialError = 0;
        pythonLauncherReady = Math.abs(launcherVel - targetLauncherVel) <= velocityTolerance;

        if (!pythonTargetFound) {
            pythonGoodReadings = 0;
            pythonPreviousAxialTimeNs = 0;
            return;
        }

        pythonYawError = pythonTx;
        double rawYaw = -pythonYawError * AimConfig.PYTHON_YAW_GAIN
                - angularVelRadPerSec * AimConfig.PYTHON_ROTATION_VEL_GAIN;
        double clampedTurn = Math.max(-AimConfig.PYTHON_MAX_AUTO_YAW,
                Math.min(AimConfig.PYTHON_MAX_AUTO_YAW, rawYaw));

        pythonAxialError = -(AimConfig.PYTHON_AXIAL_TARGET_INCHES - pythonRangeInches);
        long nowNs = System.nanoTime();
        double dt = pythonPreviousAxialTimeNs == 0 ? 0.0 : (nowNs - pythonPreviousAxialTimeNs) / 1e9;
        if (dt > 0.0 && dt < 0.1) {
            pythonAxialIntegral += pythonAxialError * dt;
        }
        double derivative = dt > 0.0 ? (pythonAxialError - pythonPreviousAxialError) / dt : 0.0;
        double rawAxial = AimConfig.PYTHON_AXIAL_P * pythonAxialError
                + AimConfig.PYTHON_AXIAL_I * pythonAxialIntegral
                + AimConfig.PYTHON_AXIAL_D * derivative
                + AimConfig.PYTHON_AXIAL_F;
        double clampedAxial = Math.max(-AimConfig.PYTHON_MAX_AUTO_AXIAL,
                Math.min(AimConfig.PYTHON_MAX_AUTO_AXIAL, rawAxial));
        pythonPreviousAxialError = pythonAxialError;
        pythonPreviousAxialTimeNs = nowNs;

        pythonYawAligned = Math.abs(pythonYawError) <= AimConfig.PYTHON_YAW_ERROR_TOL;
        pythonAxialAligned = Math.abs(pythonAxialError) <= AimConfig.PYTHON_AXIAL_ERROR_TOL;

        if (pythonYawAligned && pythonAxialAligned) {
            pythonAimLocked = true;
            pythonGoodReadings++;
            if (pythonLauncherReady && pythonGoodReadings >= AimConfig.PYTHON_CORRECT_READINGS_BEFORE_SHOOT) {
                pythonAutoLaunch = true;
            }
            pythonAutoForward = 0;
            pythonAutoTurn = 0;
        } else {
            pythonGoodReadings = 0;
            pythonAutoForward = pythonAxialAligned ? 0 : clampedAxial;
            pythonAutoTurn = pythonYawAligned ? 0 : clampedTurn;
        }
    }

    public boolean hasPythonTarget() {
        return pythonTargetFound;
    }

    public int getPythonCluster() {
        return pythonCluster;
    }

    public String getPythonClusterName() {
        return pythonTargetFound && pythonCluster >= 0 && pythonCluster < PYTHON_CLUSTER_NAMES.length
                ? PYTHON_CLUSTER_NAMES[pythonCluster]
                : "None";
    }

    public double getPythonTx() {
        return pythonTx;
    }

    public double getPythonRangeInches() {
        return pythonRangeInches;
    }

    public double getAutoAimForward() {
        return pythonAutoForward;
    }

    public double getAutoAimTurn() {
        return pythonAutoTurn;
    }

    public boolean isPythonYawAligned() {
        return pythonYawAligned;
    }

    public boolean isPythonAxialAligned() {
        return pythonAxialAligned;
    }

    public boolean isAutoAimLocked() {
        return pythonAimLocked;
    }

    public boolean isAutoAimReadyToLaunch() {
        return pythonAutoLaunch;
    }

    private static int pythonClusterFromTagRange(int minId, int maxId) {
        if (minId >= RobotConstants.TAG_RED_SCORING_MIN && maxId <= RobotConstants.TAG_RED_SCORING_MAX) return 0;
        if (minId >= RobotConstants.TAG_RED_AUDIENCE_MIN && maxId <= RobotConstants.TAG_RED_AUDIENCE_MAX) return 1;
        if (minId >= RobotConstants.TAG_BLUE_SCORING_MIN && maxId <= RobotConstants.TAG_BLUE_SCORING_MAX) return 2;
        if (minId >= RobotConstants.TAG_BLUE_AUDIENCE_MIN && maxId <= RobotConstants.TAG_BLUE_AUDIENCE_MAX) return 3;
        return -1;
    }

    /**
     * True if a tag in [minId, maxId] is in view right now.
     * Supports both pipeline 0 (fiducial results) and pipeline 3 (Python SnapScript cluster).
     */
    public boolean isHiveTipped(int minId, int maxId) {
        tipped = false;

        if (pythonAutoAimEnabled) {
            int expectedCluster = pythonClusterFromTagRange(minId, maxId);
            tipped = pythonTargetFound && (expectedCluster == -1 || pythonCluster == expectedCluster);
            return tipped;
        }

        if (hasTarget() && result.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
                int id = fr.getFiducialId();
                if (id >= minId && id <= maxId) {
                    tipped = true;
                    break;
                }
            }
        }

        return tipped;
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}
