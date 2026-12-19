package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/*
 * Launcher + intake values you can change live from FTC Dashboard.
 * Must stay 'public static' (not 'final'). Dashboard changes are lost on restart.
 * Flywheel speeds are in ticks/sec (what setVelocity() and getVelocity() use).
 */
@Config
public class LauncherConfig {
    // Flywheel. Confirmed working values.
    public static double KP = 35.0;
    public static double KI = 0.0;
    public static double KD = 2.5;
    public static double KF = 13.0;

    public static double TARGET_VELOCITY = 1919; // 4 for 4 into the hive, 5 out of 5 runs

    public static double VELOCITY_TOLERANCE = 50;
    public static double REVERSE_POWER = 0.5;

    public static double FEEDER_REST_POS = 0.3;
    public static double FEEDER_FEED_POS = 0.04;

    // Shooting (autos and SimpleShootTest), in seconds
    public static double SPINUP_SECONDS = 5.0;   // flywheel runs this long before the gate opens
    public static double SHOOT_TIME = 4.0;       // gate open + intake + transfer on, long enough for 4 balls
    public static double SCAN_TIME = 8.0;        // autos look for the hive tags this long (flywheel spins meanwhile)
    public static double LONG_SCAN_TIME = 10.0;  // RedScoring and BlueAudience look longer, in case our partner tips the hive

    // Feed motors while shooting
    public static double FLOWER_HOLD_POWER = -0.05; // low reverse bias while Pedro auto runs; tune on the robot
    public static double FLOWER_LOWER_POWER = 0.30;   // positive power to lower/drop the flower in Pedro auto
    public static double FEED_INTAKE_POWER = -0.8;   // flower robot intake, negative pulls in (teleop intakePower)
    public static double TRANSFER_POWER = 0.7;       // carries balls up to the gate (teleop transferPower)

    // Red Audience Pedro: one timed spin-up, then keep the wheel running between shots.
    public static double PEDRO_SPINUP_SECONDS = 5.5;
    public static double PEDRO_FEED_SECONDS = 2.0; // gate open for one full load of four, after spin-up
    // Pinpoint must report both a close pose and a nearly stationary chassis.
    public static double PEDRO_POSITION_TOLERANCE_IN = 1.0;
    public static double PEDRO_SETTLE_SPEED_IN_PER_SEC = 1.0;
    public static double PEDRO_SETTLE_TURN_DEG_PER_SEC = 5.0;
    public static double PEDRO_SETTLE_MS = 200;
    public static double PEDRO_HEADING_TIMEOUT_MS = 2000;
    public static double PEDRO_HEADING_TOLERANCE_DEG = 3.0;

    // Red Audience BIOBUZZ test. Initial estimates; tune at the field before competition.
    public static double PEDRO_PARK_RESERVE_SEC = 3.0;
    public static double PEDRO_UNDER_HIVE_PARK_RESERVE_SEC = 5.5;
    public static double PEDRO_FLOWER_TRAVEL_SEC = 6.0; // simulated 5.7 s round trip, excluding feed and park
    public static double PEDRO_FAR_SCAN_SEC = 0.65;
    public static double PEDRO_FAR_TY_TOLERANCE_DEG = 3.0; // same shooting pose, same cell elevation
    public static double FLOWER_APPROACH_IN_PER_SEC = 8.0;
    public static double FLOWER_APPROACH_TIMEOUT_MS = 1600;
    public static double FLOWER_LOWER_MS = 300;
    public static double FLOWER_RAISE_MS = 300;
    public static double FLOWER_COLLECT_MS = 350;
    // Measure from Pedro's pose origin to the lowered bar tip, not the wall or the hinge.
    public static double FLOWER_FRONT_REACH_IN = 14.0;

    // LauncherParityTest (opmodes/tests) only
    public static double READY_TIMEOUT = 2.0;

    // StandaloneBlueScoringAuto (opmodes/tests) only
    public static double MIN_SPINUP_TIME = 2.0;      // seconds the flywheel runs before it's allowed to fire
    public static double STEADY_TOLERANCE = 25;      // ticks/sec, tighter than VELOCITY_TOLERANCE (teleop uses 41)
    public static int STEADY_CHECKS = 100;           // loops in a row inside STEADY_TOLERANCE before firing
    public static double STEADY_TIMEOUT = 5.0;       // seconds to wait for a steady flywheel, then fire anyway

    // FlywheelStabilityTest (opmodes/tests) only. No balls, gate stays closed, runs until STOP.
    public static double STABILITY_SAMPLE_MS = 50;
    public static boolean STABILITY_INTAKE_ON = false;   // run the intake during the test (adds load)
    public static boolean STABILITY_TRANSFER_ON = false; // run the transfer during the test (adds load)
    public static double STABILITY_STEADY_AFTER_SECONDS = 10; // steady-state stats only use samples after this
}
