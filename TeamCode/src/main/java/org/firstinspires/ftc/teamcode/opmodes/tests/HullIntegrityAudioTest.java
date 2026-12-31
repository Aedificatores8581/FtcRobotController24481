package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.HullIntegritySpeaker;

@TeleOp(name = "Hull Integrity Audio Test", group = "Test")
public class HullIntegrityAudioTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Initialize the speaker (automatically measures all 29 WAV durations)
        HullIntegritySpeaker speaker = new HullIntegritySpeaker(hardwareMap.appContext);

        int testPercent = 85; // Starting test number
        boolean dpadUpLast = false;
        boolean dpadDownLast = false;
        boolean dpadRightLast = false;
        boolean dpadLeftLast = false;

        telemetry.addData("Status", "Audio Loaded. Press Play to test.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Adjust number by +1 / -1 with D-pad Up / Down
            if (gamepad1.dpad_up && !dpadUpLast) {
                testPercent = Math.min(100, testPercent + 1);
            }
            if (gamepad1.dpad_down && !dpadDownLast) {
                testPercent = Math.max(0, testPercent - 1);
            }

            // Adjust number by +10 / -10 with D-pad Right / Left
            if (gamepad1.dpad_right && !dpadRightLast) {
                testPercent = Math.min(100, testPercent + 10);
            }
            if (gamepad1.dpad_left && !dpadLeftLast) {
                testPercent = Math.max(0, testPercent - 10);
            }

            // Update button edge-detection states
            dpadUpLast = gamepad1.dpad_up;
            dpadDownLast = gamepad1.dpad_down;
            dpadRightLast = gamepad1.dpad_right;
            dpadLeftLast = gamepad1.dpad_left;

            // Press 'A' to speak the selected test percentage
            if (gamepad1.a) {
                speaker.announce(testPercent);
            }

            // Must call update() every loop for non-blocking playback
            speaker.update();

            // Display controls and current test number on Driver Station
            telemetry.addData("Test Percentage", "%d%%", testPercent);
            telemetry.addLine("-------------------------");
            telemetry.addLine("D-Pad Up / Down: +/- 1%");
            telemetry.addLine("D-Pad Right / Left: +/- 10%");
            telemetry.addLine("Button A: Speak Announcement");
            telemetry.update();
        }
    }
}
