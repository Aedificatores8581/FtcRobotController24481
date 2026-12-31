package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;
import android.media.MediaPlayer;
import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.HashMap;
import java.util.LinkedList;
import java.util.Map;
import java.util.Queue;

public class HullIntegritySpeaker {

    private final Context context;
    private final Map<String, AudioClip> soundLibrary = new HashMap<>();
    private final Queue<AudioClip> audioQueue = new LinkedList<>();
    private final ElapsedTime clipTimer = new ElapsedTime();

    private long currentClipDuration = 0;
    private boolean isPlaying = false;

    // Adjust this to control pacing between words:
    // Negative number (e.g., -40) overlaps words slightly for smoother speech.
    // Positive number (e.g., 50) adds a tiny pause between words.
    private static final long GAP_OFFSET_MS = -30;

    private static class AudioClip {
        int resID;
        long durationMs;

        AudioClip(int resID, long durationMs) {
            this.resID = resID;
            this.durationMs = durationMs;
        }
    }

    public HullIntegritySpeaker(Context context) {
        this.context = context;
        preloadAllSounds();
    }

    private void preloadAllSounds() {
        loadSoundAutoDuration("hull_integrity");
        loadSoundAutoDuration("percent");

        for (int i = 0; i <= 19; i++) {
            loadSoundAutoDuration("num_" + i);
        }
        for (int i = 20; i <= 100; i += 10) {
            loadSoundAutoDuration("num_" + i);
        }
    }

    private void loadSoundAutoDuration(String fileName) {
        int resID = context.getResources().getIdentifier(
                fileName, "raw", context.getPackageName());

        if (resID != 0) {
            long exactDuration = getAudioDurationMs(resID);
            soundLibrary.put(fileName, new AudioClip(resID, exactDuration));
            SoundPlayer.getInstance().preload(context, resID);
        }
    }

    /**
     * Automatically reads the exact duration of a raw audio file in milliseconds.
     */
    private long getAudioDurationMs(int resID) {
        MediaPlayer mp = MediaPlayer.create(context, resID);
        if (mp != null) {
            long duration = mp.getDuration();
            mp.release(); // Free memory immediately
            return Math.max(50, duration + GAP_OFFSET_MS);
        }
        return 500; // Fallback duration if file metadata fails to read
    }

    /**
     * Queues the full announcement without blocking the robot loop.
     */
    public void announce(int percent) {
        if (isPlaying || !audioQueue.isEmpty()) {
            return; // Ignore if already speaking
        }

        // 1. Queue "Hull integrity"
        queueClip("hull_integrity");

        // 2. Queue the number
        if (percent <= 19 || percent == 100) {
            queueClip("num_" + percent);
        } else {
            int tens = (percent / 10) * 10;
            int ones = percent % 10;

            queueClip("num_" + tens);
            if (ones > 0) {
                queueClip("num_" + ones);
            }
        }

        // 3. Queue "percent"
        queueClip("percent");
    }

    private void queueClip(String fileName) {
        AudioClip clip = soundLibrary.get(fileName);
        if (clip != null) {
            audioQueue.add(clip);
        }
    }

    /**
     * Call every loop inside while (opModeIsActive()). Non-blocking.
     */
    public void update() {
        if (isPlaying) {
            if (clipTimer.milliseconds() >= currentClipDuration) {
                isPlaying = false;
            } else {
                return;
            }
        }

        if (!isPlaying && !audioQueue.isEmpty()) {
            AudioClip nextClip = audioQueue.poll();
            if (nextClip != null) {
                SoundPlayer.getInstance().startPlaying(context, nextClip.resID);
                currentClipDuration = nextClip.durationMs;
                clipTimer.reset();
                isPlaying = true;
            }
        }
    }
}
