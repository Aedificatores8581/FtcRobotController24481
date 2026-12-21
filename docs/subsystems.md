# Subsystem API

`Robot` constructs each subsystem and calls its lifecycle methods. After successful initialization, use the named field for commands and readings. For example, `public void drive(double forward, double strafe, double turn)` is the declaration; `robot.drive.drive(0, 0, 0)` is a call.

Hardware names are case-sensitive. Match the names from [RobotConstants](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConstants.java) to the active configuration on the Driver Station.

## Drivetrain: `robot.drive`

**Devices:** `FL`, `BL`, `FR`, `BR` (`DcMotor`).

### Drivetrain lifecycle

- `public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry)` saves the device map and telemetry for wheel setup and drive reporting.
- `public void init()` maps the motors, reverses the left side and sets the right side forward so the wheels agree on forward motion. All four use `BRAKE` at zero power.
- `public void update()` mixes the stored request into four wheel powers, scales them together if any magnitude exceeds 1, then writes them and reports `Drive` telemetry. The request persists until replaced.
- `public void stop()` clears the request and immediately writes zero to all four motors so stopping does not depend on another loop.

### Motion command

- `public void drive(double forward, double strafe, double turn)` stores three robot-relative inputs from −1 to 1, with positive values meaning forward, right and clockwise respectively. The last request before `robot.update()` wins, so send zeros when the sticks center.

## Odometry: `robot.odo`

**Device:** `pinpoint` (`GoBildaPinpointDriver`).

### Odometry lifecycle

- `public Odometry(HardwareMap hardwareMap, Telemetry telemetry)` saves the device map and telemetry for Pinpoint setup and pose reporting.
- `public void init()` maps Pinpoint, sets pod offsets in millimeters, encoder resolution and directions, then resets position and IMU. Keep the robot still so the starting frame is accurate.
- `public void update()` refreshes Pinpoint and reports X, Y and heading in `Pose` telemetry so the loop can track progress.
- `public void stop()` does nothing. Ending the loop does not reset the pose.

### Position and rotation

- `public double getXInches()` returns displacement in inches along the starting forward axis. Use it to measure progress from the start, even after turning.
- `public double getYInches()` returns displacement in inches along the starting lateral axis. Positive means left, not the positive drive-strafe direction.
- `public double getHeadingDegrees()` returns the heading in degrees for turn and alignment checks. Positive rotation is counterclockwise, **opposite** the positive drive-turn command.
- `public double getHeadingVelocityRadPerSec()` returns angular velocity in radians per second so you can tell whether the robot is still turning.

## Intake: `robot.intake`

**Devices:** `intake`, `transfer` (`DcMotor`).

### Intake lifecycle

- `public Intake(HardwareMap hardwareMap, Telemetry telemetry)` saves the device map and telemetry so one object can control and report both rollers.
- `public void init()` maps both motors and sets only the intake motor to `RUN_WITHOUT_ENCODER` for direct power control.
- `public void update()` reports the commanded on/off state under `Intake + transfer`. This tells you what the code requested, not how many balls are present.
- `public void stop()` calls `off()` so neither roller stays powered when the OpMode ends.

### Roller commands

- `public void on()` immediately powers both motors to collect and transfer balls. Defaults are −0.8 for intake and +0.7 for transfer.
- `public void toggle()` switches between `on()` and `off()`. Call once per button press to avoid switching every loop.
- `public void off()` clears the running flag and immediately sets both powers to zero so collection stops without waiting for an update.

## Launcher: `robot.launcher`

**Devices:** `launcher` (`DcMotorEx`), `feeder` (`Servo`).

### Launcher lifecycle

- `public Launcher(HardwareMap hardwareMap, Telemetry telemetry)` saves the device map and telemetry for flywheel and gate setup and speed reporting.
- `public void init()` maps both devices, applies the configured motor direction, selects `RUN_USING_ENCODER` for velocity control and sets `FLOAT` for coasting. It closes the gate to prevent early feeding.
- `public void update()` reports measured speed, target, error and spin time so you can diagnose slow spin-up. It does not resend the velocity command.
- `public void stop()` cuts flywheel power **and** closes the gate to prevent further feeding. Allow the wheel to coast down.

### Flywheel and feeder

- `public void spinUp()` sends PIDF and the velocity target once and starts a timer. Calling it while spinning does not reset the timer or resend tuning changes.
- `public double getVelocity()` returns measured flywheel speed in ticks per second, not RPM. Compare it with the target before feeding.
- `public double spinSeconds()` returns elapsed commanded spin time, or zero when stopped or reversing. Use it for timing, not as proof of readiness.
- `public void stopFlywheel()` clears the spinning flag and cuts power without changing the gate, so you can control the two independently.
- `public void reverse(double power)` clears the spinning flag and applies `-Math.abs(power)` to back out a stuck ball.
- `public void feed()` immediately opens the gate (default 0.04) to admit balls. It does not start the rollers.
- `public void retractFeeder()` immediately closes the gate (default 0.30) to hold balls back. It does not stop the rollers.

## Vision: `robot.vision`

**Devices:** `limelight` (`Limelight3A`), `limelightservo` (`Servo`).

### Vision lifecycle

- `public Vision(HardwareMap hardwareMap, Telemetry telemetry)` saves the device map and telemetry for camera setup and target reporting.
- `public void init()` maps the camera and tilt servo, selects pipeline 0 and starts the camera and Dashboard stream for live inspection. It leaves the tilt unchanged.
- `public void update()` reads the latest frame, chooses the cluster with the most tags (closest to horizontal center on ties) and reports camera status, tags and aim. To reduce jitter, it smooths median angles over up to ten samples, weighting newer samples more and clearing history on cluster change or loss.
- `public void stop()` does nothing. Do not rely on `robot.stop()` to explicitly shut down the camera stream.

### Camera and raw readings

- `public void setServoPosition(double position)` commands the tilt servo immediately so the OpMode can point the camera at a target.
- `public void setPipeline(int pipeline)` switches the camera's processing pipeline. It does not change how Java parses the results.
- `public boolean hasTarget()` checks that the cached result is valid and younger than `AimConfig.MAX_STALENESS_MS` (default 150 ms). This rejects old frames if the camera stalls.
- `public double getTx()` returns the raw horizontal angle in degrees or zero without a fresh target. Check `hasTarget()` before treating zero as centered.
- `public double getTy()` returns the raw vertical angle in degrees or zero without a fresh target. Check `hasTarget()` before using it for vertical alignment.

### Cluster aiming and hive detection

After an update, check **both** `robot.vision.hasTarget()` and `robot.vision.hasAimTarget()` before using cluster readings. Selection alone filters neither stale frames nor opposing alliances.

- `public boolean hasAimTarget()` tells you whether the selector found a recognized hive cluster, rather than just any valid camera target.
- `public double getAimTx()` returns the smoothed horizontal cluster angle in degrees for steering. It resets to zero when the cluster is lost.
- `public double getAimTy()` returns the smoothed vertical cluster angle in degrees for alignment. It resets to zero when the cluster is lost.
- `public String getAimClusterName()` returns the selected cluster name or `"None"` so you can verify the selection in telemetry.
- `public boolean isHiveTipped(int minId, int maxId)` checks a fresh result for any tag in the inclusive ID range, not the physical hive angle. Use red scoring 30–33, red audience 34–37, blue audience 38–41 or blue scoring 42–45.

## Configuration and ownership

`RobotConstants` holds shared names, directions, offsets and auto defaults. `LauncherConfig` supplies flywheel PIDF, velocity, gate positions, feed powers, scan times and auto flower hold. `AimConfig` supplies shared targeting gains and limits. Dashboard changes to `@Config` fields do not persist across app restarts. Record verified values in source.

`flower` is a separate motor managed by `AutoBase` or the active TeleOp. `lightLeft` and `lightRight` are servo outputs managed by the active TeleOp. None is a `Robot` field.

[Read the subsystem implementations](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems) · [Trace the update order](architecture.md#follow-one-control-loop)
