package org.firstinspires.ftc.teamcode.Utilities;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Triggers distinct gamepad rumble cues on Player 1 ({@code gamepad1}) at the
 * significant milestones of a 2-minute (120 s) FTC BIOBUZZ TeleOp period:
 * <ul>
 *     <li><b>1:00 remaining (60 s elapsed)</b> — Flower ownership &amp; all remaining
 *         Nectar unlocked (Rules G410 &amp; G426; Table 9-1 Chime).</li>
 *     <li><b>0:20 remaining (100 s elapsed)</b> — Final 20 seconds / Endgame cue
 *         (Table 9-1 Train Whistle).</li>
 *     <li><b>0:10 remaining (110 s elapsed)</b> — Return to Alliance Loading Zone
 *         to Park (Section 10.5.4 / 10.5.5).</li>
 *     <li><b>0:05 remaining (115 s elapsed)</b> — Urgent final 5-second Park alert.</li>
 *     <li><b>0:00 remaining (120 s elapsed)</b> — Match end; stop robot motion
 *         (Rule G404; Table 9-1 3-second Buzzer).</li>
 * </ul>
 */
public class MatchBuzzers {
    public static final double TELEOP_DURATION_SECONDS = 120.0;

    /**
     * Ordered chronologically by elapsed TeleOp time. Each cue uses a distinct
     * rumble cadence so Driver 1 can tell milestones apart purely by feel.
     */
    public enum Cue {
        // 1:00 left: double medium knock — Flower Nectar scoring (G410) & all remaining Nectar (G426) unlocked.
        FLOWERS_AND_NECTAR_UNLOCKED(60.0, "1:00 — Flowers & Nectar unlocked", new Step[]{
                new Step(1.0, 0.5, 250),
                new Step(0.0, 0.0, 150),
                new Step(1.0, 0.5, 250)
        }),
        // 0:20 left: triple burst — matches Table 9-1 Train Whistle (final 20 seconds).
        FINAL_20_SECONDS(100.0, "0:20 — Final 20s (Train Whistle)", new Step[]{
                new Step(1.0, 0.8, 200),
                new Step(0.0, 0.0, 100),
                new Step(1.0, 0.8, 200),
                new Step(0.0, 0.0, 100),
                new Step(1.0, 0.8, 200)
        }),
        // 0:10 left: single solid warning — wrap up scoring and drive back to Loading Zone to Park.
        PARK_WARNING_10S(110.0, "0:10 — Head to Loading Zone (Park)", new Step[]{
                new Step(1.0, 1.0, 500)
        }),
        // 0:05 left: four rapid light-motor pulses — urgent Park now cue.
        PARK_NOW_5S(115.0, "0:05 — Park NOW", new Step[]{
                new Step(0.7, 1.0, 100),
                new Step(0.0, 0.0, 70),
                new Step(0.7, 1.0, 100),
                new Step(0.0, 0.0, 70),
                new Step(0.7, 1.0, 100),
                new Step(0.0, 0.0, 70),
                new Step(0.7, 1.0, 100)
        }),
        // 0:00 left: long full buzzer — TeleOp ended, hands off controls (G404).
        MATCH_END(120.0, "0:00 — Match End (Stop)", new Step[]{
                new Step(1.0, 1.0, 1000)
        });

        public final double elapsedSeconds;
        public final String label;
        private final Step[] steps;

        Cue(double elapsedSeconds, String label, Step[] steps) {
            this.elapsedSeconds = elapsedSeconds;
            this.label = label;
            this.steps = steps;
        }

        public double remainingSeconds() {
            return Math.max(0.0, TELEOP_DURATION_SECONDS - elapsedSeconds);
        }

        /** Builds a fresh RumbleEffect instance so no mutable SDK object is ever shared. */
        public Gamepad.RumbleEffect buildRumbleEffect() {
            Gamepad.RumbleEffect.Builder builder = new Gamepad.RumbleEffect.Builder();
            for (Step step : steps) {
                builder.addStep(step.leftPower, step.rightPower, step.durationMs);
            }
            return builder.build();
        }

        int stepCount() {
            return steps.length;
        }

        int totalDurationMs() {
            int total = 0;
            for (Step step : steps) {
                total += step.durationMs;
            }
            return total;
        }
    }

    private static final class Step {
        final double leftPower;
        final double rightPower;
        final int durationMs;

        Step(double leftPower, double rightPower, int durationMs) {
            this.leftPower = leftPower;
            this.rightPower = rightPower;
            this.durationMs = durationMs;
        }
    }

    interface Rumbler {
        void play(Cue cue);
        void stop();
    }

    private static final Cue[] CUES = Cue.values();

    private final Rumbler rumbler;
    private final DoubleSupplier clockSeconds;
    private boolean started;
    private double startTimeSeconds;
    private double lastElapsedSeconds;
    private int nextCueIndex;
    private Cue lastTriggered;

    public MatchBuzzers(Gamepad gamepad) {
        this(gamepadRumbler(gamepad), new ElapsedTime()::seconds);
    }

    MatchBuzzers(Rumbler rumbler, DoubleSupplier clockSeconds) {
        this.rumbler = rumbler;
        this.clockSeconds = clockSeconds;
    }

    private static Rumbler gamepadRumbler(Gamepad gamepad) {
        return new Rumbler() {
            @Override
            public void play(Cue cue) {
                if (gamepad != null) {
                    gamepad.runRumbleEffect(cue.buildRumbleEffect());
                }
            }

            @Override
            public void stop() {
                if (gamepad != null) {
                    gamepad.stopRumble();
                }
            }
        };
    }

    /** Anchors the 2-minute TeleOp match timer at PLAY and clears any prior alert state. */
    public void start() {
        double now = clockSeconds.getAsDouble();
        startTimeSeconds = Double.isFinite(now) ? now : 0.0;
        lastElapsedSeconds = 0.0;
        nextCueIndex = 0;
        lastTriggered = null;
        started = true;
        rumbler.stop();
    }

    /**
     * Checks elapsed TeleOp time and fires any newly reached BIOBUZZ cue once.
     * Safe to call every loop; returns the cue triggered on this tick, or {@code null}.
     */
    public Cue update() {
        if (!started) {
            return null;
        }
        double now = clockSeconds.getAsDouble();
        if (!Double.isFinite(now)) {
            return null;
        }
        double elapsed = Math.max(lastElapsedSeconds, now - startTimeSeconds);
        lastElapsedSeconds = elapsed;

        Cue triggered = null;
        while (nextCueIndex < CUES.length && elapsed >= CUES[nextCueIndex].elapsedSeconds) {
            triggered = CUES[nextCueIndex];
            nextCueIndex++;
        }
        if (triggered != null) {
            lastTriggered = triggered;
            rumbler.play(triggered);
        }
        return triggered;
    }

    /** Stops any active controller rumble and disarms future cues until {@link #start()}. */
    public void stop() {
        started = false;
        rumbler.stop();
    }

    public boolean isStarted() {
        return started;
    }

    public double getElapsedSeconds() {
        return started ? lastElapsedSeconds : 0.0;
    }

    public double getRemainingSeconds() {
        return Math.max(0.0, TELEOP_DURATION_SECONDS - getElapsedSeconds());
    }

    public String getFormattedRemainingTime() {
        int totalSeconds = (int) Math.ceil(getRemainingSeconds());
        if (getRemainingSeconds() <= 0.0) {
            totalSeconds = 0;
        }
        int minutes = totalSeconds / 60;
        int seconds = totalSeconds % 60;
        return String.format(Locale.US, "%d:%02d", minutes, seconds);
    }

    public Cue getLastTriggeredCue() {
        return lastTriggered;
    }

    public String getPhaseLabel() {
        if (!started) {
            return "Ready";
        }
        if (lastTriggered != null) {
            return lastTriggered.label;
        }
        return "2:00–1:00 — Hive tips & Pollen (No Nectar in Flowers)";
    }

    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) {
            return;
        }
        telemetry.addData("Match remaining", getFormattedRemainingTime());
        telemetry.addData("Match phase", getPhaseLabel());
    }
}
