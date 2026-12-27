package org.firstinspires.ftc.teamcode.Utilities;

import org.firstinspires.ftc.teamcode.Utilities.MatchBuzzers.Cue;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

public class MatchBuzzersTest {
    private static final class Fixture {
        double clockSeconds;
        final List<Cue> played = new ArrayList<>();
        int stopCount;
        final MatchBuzzers buzzers;

        Fixture() {
            buzzers = new MatchBuzzers(new MatchBuzzers.Rumbler() {
                @Override
                public void play(Cue cue) {
                    played.add(cue);
                }

                @Override
                public void stop() {
                    stopCount++;
                }
            }, () -> clockSeconds);
        }

        Cue advanceTo(double seconds) {
            clockSeconds = seconds;
            return buzzers.update();
        }
    }

    @Test
    public void nothingFiresBeforeStartEvenAfterLongInitWait() {
        Fixture f = new Fixture();
        assertFalse(f.buzzers.isStarted());
        assertEquals("2:00", f.buzzers.getFormattedRemainingTime());
        assertEquals("Ready", f.buzzers.getPhaseLabel());

        assertNull(f.advanceTo(75.0));
        assertNull(f.advanceTo(200.0));
        assertTrue(f.played.isEmpty());
        assertNull(f.buzzers.getLastTriggeredCue());
    }

    @Test
    public void startAnchorsTimerIgnoringPreStartInitTime() {
        Fixture f = new Fixture();
        f.clockSeconds = 185.0; // Robot waited over 3 minutes in init_loop.
        f.buzzers.start();
        assertTrue(f.buzzers.isStarted());
        assertEquals(1, f.stopCount);

        assertNull(f.advanceTo(185.0 + 59.99));
        assertTrue(f.played.isEmpty());

        assertEquals(Cue.FLOWERS_AND_NECTAR_UNLOCKED, f.advanceTo(185.0 + 60.0));
        assertEquals(Arrays.asList(Cue.FLOWERS_AND_NECTAR_UNLOCKED), f.played);
    }

    @Test
    public void allBioBuzzMilestonesFireOnceInExactOrder() {
        Fixture f = new Fixture();
        f.buzzers.start();

        assertNull(f.advanceTo(0.0));
        assertEquals("2:00", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(59.99));
        assertTrue(f.played.isEmpty());

        // 1:00 left — Flower ownership (G410) & all remaining Nectar (G426) unlocked.
        assertEquals(Cue.FLOWERS_AND_NECTAR_UNLOCKED, f.advanceTo(60.0));
        assertEquals("1:00", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(60.02));
        assertNull(f.advanceTo(99.99));

        // 0:20 left — Official Table 9-1 Train Whistle.
        assertEquals(Cue.FINAL_20_SECONDS, f.advanceTo(100.0));
        assertEquals("0:20", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(109.99));

        // 0:10 left — Return to Loading Zone for TeleOp Park (5 pts).
        assertEquals(Cue.PARK_WARNING_10S, f.advanceTo(110.0));
        assertEquals("0:10", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(114.99));

        // 0:05 left — Urgent Park now alert.
        assertEquals(Cue.PARK_NOW_5S, f.advanceTo(115.0));
        assertEquals("0:05", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(119.99));

        // 0:00 left — Match End (G404 stop motion).
        assertEquals(Cue.MATCH_END, f.advanceTo(120.0));
        assertEquals("0:00", f.buzzers.getFormattedRemainingTime());
        assertNull(f.advanceTo(120.5));
        assertNull(f.advanceTo(180.0));
        assertEquals("0:00", f.buzzers.getFormattedRemainingTime());

        assertEquals(Arrays.asList(
                Cue.FLOWERS_AND_NECTAR_UNLOCKED,
                Cue.FINAL_20_SECONDS,
                Cue.PARK_WARNING_10S,
                Cue.PARK_NOW_5S,
                Cue.MATCH_END
        ), f.played);
    }

    @Test
    public void clockJumpPastMultipleCuesPlaysOnlyMostRecentCue() {
        Fixture f = new Fixture();
        f.buzzers.start();

        assertEquals(Cue.PARK_WARNING_10S, f.advanceTo(112.0));
        assertEquals(Arrays.asList(Cue.PARK_WARNING_10S), f.played);
        assertEquals(Cue.PARK_WARNING_10S, f.buzzers.getLastTriggeredCue());

        assertEquals(Cue.PARK_NOW_5S, f.advanceTo(115.0));
        assertEquals(Cue.MATCH_END, f.advanceTo(120.0));
        assertEquals(Arrays.asList(
                Cue.PARK_WARNING_10S,
                Cue.PARK_NOW_5S,
                Cue.MATCH_END
        ), f.played);
    }

    @Test
    public void stopDisarmsAlertsAndRestartReplaysFromBeginning() {
        Fixture f = new Fixture();
        f.buzzers.start();
        assertEquals(Cue.FLOWERS_AND_NECTAR_UNLOCKED, f.advanceTo(60.0));

        f.buzzers.stop();
        assertFalse(f.buzzers.isStarted());
        assertEquals(2, f.stopCount);
        assertNull(f.advanceTo(120.0));
        assertEquals(1, f.played.size());

        // Starting a new match resets the cue schedule.
        f.clockSeconds = 300.0;
        f.buzzers.start();
        assertEquals(3, f.stopCount);
        assertNull(f.buzzers.getLastTriggeredCue());
        assertNull(f.advanceTo(359.0));
        assertEquals(Cue.FLOWERS_AND_NECTAR_UNLOCKED, f.advanceTo(360.0));
        assertEquals(2, f.played.size());
    }

    @Test
    public void nonFiniteAndBackwardClockReadingsAreIgnoredSafely() {
        Fixture f = new Fixture();
        f.buzzers.start();
        assertNull(f.advanceTo(Double.NaN));
        assertNull(f.advanceTo(Double.POSITIVE_INFINITY));
        assertNull(f.advanceTo(-10.0));
        assertTrue(f.played.isEmpty());
        assertEquals(0.0, f.buzzers.getElapsedSeconds(), 1e-9);

        assertEquals(Cue.FLOWERS_AND_NECTAR_UNLOCKED, f.advanceTo(60.0));
        assertNull(f.advanceTo(50.0)); // Backward clock glitch cannot re-trigger.
        assertEquals(60.0, f.buzzers.getElapsedSeconds(), 1e-9);
        assertEquals(1, f.played.size());
    }

    @Test
    public void nullGamepadDoesNotThrow() {
        MatchBuzzers buzzers = new MatchBuzzers(null);
        buzzers.start();
        buzzers.update();
        buzzers.stop();
        assertFalse(buzzers.isStarted());
    }

    @Test
    public void cuesAreChronologicalHaveDistinctPatternsAndBuildValidEffects() {
        Cue[] cues = Cue.values();
        double previousElapsed = -1.0;
        Set<String> signatures = new HashSet<>();

        for (Cue cue : cues) {
            assertTrue("Cues must be strictly ascending in time", cue.elapsedSeconds > previousElapsed);
            assertTrue("Cue elapsed time must fit within TeleOp",
                    cue.elapsedSeconds <= MatchBuzzers.TELEOP_DURATION_SECONDS);
            previousElapsed = cue.elapsedSeconds;

            assertNotNull(cue.buildRumbleEffect());
            assertTrue(cue.stepCount() > 0);
            assertTrue(cue.totalDurationMs() > 0);

            String signature = cue.stepCount() + ":" + cue.totalDurationMs();
            assertTrue("Expected distinct rumble signature for " + cue, signatures.add(signature));
        }
    }
}
