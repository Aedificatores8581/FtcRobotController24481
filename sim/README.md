# 24481 Pedro field lab

Run the two red audience autonomous routines locally and replay their telemetry in 3D. Nothing here connects to the Control Hub, edits TeamCode, or deploys settings.

## Start on macOS or Linux

Use Node 20+, a JDK compatible with the project Gradle wrapper, the project's normal Android SDK setup, and a WebGL 2 browser. From the repository root:

```sh
cd sim
npm ci
npm start
```

Open **http://127.0.0.1:24481**. Stop with Ctrl+C. On later runs use `npm start` from `sim/`. Restart after editing Java. `npm test` compiles and runs the desktop regression suite. The first build needs the Android and Maven dependencies; the browser uses local assets only.

Startup looks for `~/Downloads/121226_blender_chaos.glb`. To point to the same team export elsewhere, run `ROBOT_GLB=/absolute/path/to/file.glb npm start`. Conversion is local and cached in `build/robot.bin`. Without either model the viewer uses a simplified body. The converter assumes this assembly's node names, meter units, and axes. Do not commit the GLB or generated files.

## Try it

1. Start with **Under hive → A5** and visible tags. Use **Jump to step** to inspect the garden, slow flower push and return shot. **Bar** puts the camera beside the front mechanism. **Top** shows the field; drag in **Orbit** to rotate.
2. Click a minimum clearance in **Run summary** to pause at that instant. Change the partner location, time window or motion, then compare **Direct → A5**. The default partner at (36, 115) from 22–30 s is an example, not a known alliance plan.
3. Change one parameter and select **Run changes**. For example, try 20 ms loop time, 3° initial yaw error, or lost tags on return. Compare the mint simulated path against Pedro's white estimate. They coincide with zero error.
4. **Save profile** exports current inputs; **Load** reruns a profile. **Trace CSV** exports the last completed run: seconds, simulated `x,y,h`, estimated `ex,ey,eh` (inches and degrees), speed (in/s), flags (wheel=1, feed=2, intake=4, added together), flower power, opmode labels and clearances. **Record** starts from zero and saves the 3D canvas at playback speed where MediaRecorder is available. Keep the tab visible; HTML controls and telemetry are not part of the video.

## What the simulation measures

`desktop.gradle` is an opt-in Gradle init script, not an Android dependency. It compiles a desktop copy of `RedAudienceRaydensTest` and `RedAudienceUnderHiveTest` with Ivy's wall-clock waits redirected to the virtual FTC timer. `Simulation.java` runs `autoRoutine()` with the project's Pedro Follower, Foresight, path definitions and Ivy commands. A fresh JVM per run isolates tuning. It bypasses `runOpMode()`, real hardware initialization, SDK scheduling and any start delay outside `autoRoutine()`. If the opmode's private fields, timing imports or nominal settings change, update the adapter and `settings.mjs` alongside them.

- **Motion:** A first-order mecanum approximation uses Pedro's configured speeds, 80 ms lag and 300°/s yaw by default. Response percentages scale the simulated hardware; path speed and heading P change the actual desktop controller. Pod residuals are extra sensed forward/lateral inches per radian of rotation, not absolute Pinpoint settings. This model does not simulate wheel slip, contacts, battery sag or sensor latency.
- **Geometry:** Coordinates are inches from audience-left, +Y away from the audience. The illustrative field uses the [Pedro BIOBUZZ layout](https://github.com/Pedro-Pathing/Visualizer/blob/4115cae8fb39ce559dcb13322fb4f0d0dad73b8f/src/config/defaults.ts#L150-L237). Rail, wall and partner checks use axis-aligned bounds of the rotated 14.73 × 17.02″ raised robot, not the extended bar. Overlaps are warnings, not physical stops. A5 reports center location separately from Pedro's settle status, not a ruling on parking points.
- **Mechanisms:** Tags are scripted inputs, not camera images. Feed time is not measured RPM. The preload tip is assumed. Far pollen assumes four balls per completed feed, modeled pickup proximity and a horizontal aim check; eight estimated arrivals animate the second tip. No projectile physics, release forces or actual tip detection are modeled. The reach input changes the commanded approach and estimated contact, not the CAD dimensions.

Before field use, verify the Pedro reference point relative to the robot center. At starting Y=8.1071″ the centered raised envelope extends about 0.40″ behind the wall. Measure the lowered bar reach (14″ is provisional), compare loop time and motion against telemetry, and check the actual partner route before relying on timing or clearance.
