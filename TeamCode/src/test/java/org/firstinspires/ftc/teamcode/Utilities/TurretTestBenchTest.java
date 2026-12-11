package org.firstinspires.ftc.teamcode.Utilities;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.BenchMode;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.FeedforwardFit;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.RunawayGuard;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.StepMetrics;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.TrackingStats;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.VelocityTracker;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.VirtualMotion;
import org.firstinspires.ftc.teamcode.Utilities.TurretTestBench.VirtualRobot;
import org.junit.Test;

import static org.junit.Assert.*;

public class TurretTestBenchTest {
    private static final long MS = 1_000_000L;

    @Test
    public void resolveNameUsesOverrideOrFallsBackToDefault() {
        assertEquals("nectarTurret1", TurretTestBench.resolveName("", "nectarTurret1"));
        assertEquals("nectarTurret1", TurretTestBench.resolveName("   ", "nectarTurret1"));
        assertEquals("nectarTurret1", TurretTestBench.resolveName(null, "nectarTurret1"));
        assertEquals("benchServo", TurretTestBench.resolveName(" benchServo ", "nectarTurret1"));
    }

    @Test
    public void cycleModeWrapsForwardAndBackward() {
        BenchMode[] all = BenchMode.values();
        assertEquals(BenchMode.SERVO1_ONLY, TurretTestBench.cycleMode(BenchMode.IDLE, 1));
        assertEquals(all[all.length - 1], TurretTestBench.cycleMode(BenchMode.IDLE, -1));
        assertEquals(BenchMode.IDLE, TurretTestBench.cycleMode(all[all.length - 1], 1));
    }

    @Test
    public void bumpOpenLoopRoundsAndClampsToUnitRange() {
        assertEquals(0.02, TurretTestBench.bumpOpenLoop(0.0, 0.02), 1e-9);
        assertEquals(0.025, TurretTestBench.bumpOpenLoop(0.02, 0.005), 1e-9);
        assertEquals(1.0, TurretTestBench.bumpOpenLoop(0.99, 0.05), 1e-9);
        assertEquals(-1.0, TurretTestBench.bumpOpenLoop(-0.99, -0.05), 1e-9);
        assertEquals(0.02, TurretTestBench.bumpOpenLoop(Double.NaN, 0.02), 1e-9);
    }

    @Test
    public void unwrapNextDegreesTracksContinuousMultiTurnMotionWithoutDrift() {
        double unwrapped = 170.0;
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, -175.0); // +15 deg CCW across 180
        assertEquals(185.0, unwrapped, 1e-9);
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, 175.0); // -10 deg CW back across 180
        assertEquals(175.0, unwrapped, 1e-9);
        // Full 360+ continuous spin in 90-degree steps.
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, -95.0);
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, -5.0);
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, 85.0);
        unwrapped = TurretTestBench.unwrapNextDegrees(unwrapped, 175.0);
        assertEquals(535.0, unwrapped, 1e-9);

        // Invalid wrapped sample yields NaN; recovering re-anchors to the valid wrapped angle.
        assertTrue(Double.isNaN(TurretTestBench.unwrapNextDegrees(unwrapped, Double.NaN)));
        assertEquals(45.0, TurretTestBench.unwrapNextDegrees(Double.NaN, 45.0), 1e-9);
    }

    @Test
    public void clampPowerEnforcesBenchCapAndSoftLimitsWhileAllowingReturn() {
        assertEquals(0.35, TurretTestBench.clampPowerWithSoftLimit(0.8, 0.0, 0.35, 0.0), 1e-9);
        assertEquals(-0.35, TurretTestBench.clampPowerWithSoftLimit(-0.8, 500.0, 0.35, 0.0), 1e-9);
        assertEquals(0.0, TurretTestBench.clampPowerWithSoftLimit(Double.NaN, 0.0, 0.5, 0.0), 1e-9);
        assertEquals(0.0, TurretTestBench.clampPowerWithSoftLimit(0.5, 0.0, Double.NaN, 0.0), 1e-9);

        // At +175 deg with +/-170 deg soft limit, block further positive (+) travel but allow negative (-) return.
        assertEquals(0.0, TurretTestBench.clampPowerWithSoftLimit(0.3, 175.0, 0.5, 170.0), 1e-9);
        assertEquals(-0.3, TurretTestBench.clampPowerWithSoftLimit(-0.3, 175.0, 0.5, 170.0), 1e-9);

        // At -175 deg, block further negative (-) travel but allow positive (+) return.
        assertEquals(0.0, TurretTestBench.clampPowerWithSoftLimit(-0.3, -175.0, 0.5, 170.0), 1e-9);
        assertEquals(0.3, TurretTestBench.clampPowerWithSoftLimit(0.3, -175.0, 0.5, 170.0), 1e-9);
    }

    @Test
    public void velocityTrackerEstimatesConstantSpeedAtFastAndSlowLoopRates() {
        VelocityTracker tracker = new VelocityTracker();
        // Fast 200 Hz loop (5 ms) rotating at +180 deg/s.
        for (int i = 0; i <= 30; i++) {
            long t = i * 5 * MS;
            tracker.update(t, 180.0 * (i * 0.005));
        }
        assertEquals(180.0, tracker.getVelocityDegPerSec(), 1e-6);

        // Slow 10 Hz loop (100 ms > 50 ms window) still falls back to previous sample cleanly.
        tracker.reset();
        tracker.update(0L, 0.0);
        tracker.update(100 * MS, -90.0);
        assertEquals(-900.0, tracker.getVelocityDegPerSec(), 1e-6);
    }

    @Test
    public void stepMetricsMeasuresRiseOvershootSettlingAndWrapAround() {
        StepMetrics metrics = new StepMetrics();
        // Step across the +/-180 boundary: 170 -> -170 (+20 deg CCW).
        metrics.start(0L, 170.0, -170.0);
        assertTrue(metrics.isActive());
        assertEquals(20.0, metrics.getStepSizeDeg(), 1e-9);

        // At 100 ms: at 188 deg (-172 deg) -> remaining = +2 deg = 10% of 20 deg -> 90% rise time!
        metrics.update(100 * MS, -172.0, -170.0, 2.0);
        assertEquals(0.10, metrics.getRiseTimeSec(), 1e-6);
        assertEquals(0.0, metrics.getOvershootDeg(), 1e-9);
        assertFalse(metrics.isSettled());

        // At 150 ms: overshoots to -165 deg (+5 deg past -170 -> 25% overshoot), leaves tolerance.
        metrics.update(150 * MS, -165.0, -170.0, 2.0);
        assertEquals(5.0, metrics.getOvershootDeg(), 1e-9);
        assertEquals(25.0, metrics.getOvershootPercent(), 1e-6);
        assertFalse(metrics.isSettled());

        // Re-enters tolerance at 250 ms and holds for 200 ms -> settling time = 0.25 s.
        metrics.update(250 * MS, -169.0, -170.0, 2.0);
        assertFalse(metrics.isSettled());
        metrics.update(449 * MS, -170.5, -170.0, 2.0);
        assertFalse(metrics.isSettled());
        metrics.update(450 * MS, -170.2, -170.0, 2.0);
        assertTrue(metrics.isSettled());
        assertEquals(0.25, metrics.getSettlingTimeSec(), 1e-6);

        // Tiny steps (< 5 deg) are ignored so percent overshoot never blows up.
        metrics.start(500 * MS, 0.0, 3.0);
        assertFalse(metrics.isActive());
    }

    @Test
    public void feedforwardFitRecoversKsAndKvAfterSteadyStateDelay() {
        double trueKs = 0.045;
        double trueKv = 0.0032;
        FeedforwardFit fit = new FeedforwardFit();

        long now = 0L;
        for (double power : new double[]{0.25, 0.50, 0.75}) {
            double steadySpeed = (power - trueKs) / trueKv;
            // First 200 ms: startup transient (half speed) must NOT pollute steady bins.
            for (int i = 0; i < 10; i++) {
                fit.update(now, power, steadySpeed * 0.5);
                now += 20 * MS;
            }
            // Next 400 ms: steady cruising speed gets recorded after 350 ms hold.
            for (int i = 0; i < 20; i++) {
                fit.update(now, power, steadySpeed);
                now += 20 * MS;
            }
        }

        FeedforwardFit.Result result = fit.compute();
        assertTrue(result.valid);
        assertEquals(3, result.bins);
        assertEquals(trueKs, result.kS, 1e-4);
        assertEquals(trueKv, result.kV, 1e-6);
        assertEquals(1.0, result.rSquared, 1e-6);

        // Single-point kV check.
        assertEquals(trueKv, TurretTestBench.singlePointKv(0.50, trueKs, (0.50 - trueKs) / trueKv), 1e-9);
        assertTrue(Double.isNaN(TurretTestBench.singlePointKv(0.05, trueKs, 100.0)));
    }

    @Test
    public void runawayGuardIgnoresBriefOvershootBrakingButTripsOnInvertedSign() {
        RunawayGuard guard = new RunawayGuard();
        // Brief 150 ms overshoot braking: commanding -0.4 while still slowing from +200 deg/s.
        for (int ms = 0; ms <= 150; ms += 20) {
            assertFalse(guard.update(ms * MS, -0.4, 200.0 - ms));
        }
        // Reverses into commanded direction -> resets timer.
        assertFalse(guard.update(170 * MS, -0.4, -40.0));

        // Sustained wrong-way motion (inverted encoder/servo): trips at 350 ms.
        long start = 1000 * MS;
        assertFalse(guard.update(start, 0.35, -120.0));
        assertFalse(guard.update(start + 340 * MS, 0.35, -150.0));
        assertTrue(guard.update(start + 350 * MS, 0.35, -160.0));
    }

    @Test
    public void virtualTrackStartsNearZeroAndKvDramaticallyLowersRmsError() {
        double rmsWithoutKv = simulateVirtualSineTracking(0.0);
        double rmsWithKv = simulateVirtualSineTracking(1.0 / 300.0);
        assertTrue("Expected kV to reduce RMS error (" + rmsWithKv + " vs " + rmsWithoutKv + ")",
                rmsWithKv < rmsWithoutKv * 0.5);
        assertTrue("Expected tight RMS error with matched kV, got " + rmsWithKv, rmsWithKv < 1.5);
    }

    private static double simulateVirtualSineTracking(double kV) {
        Turret.Params params = new Turret.Params("Nectar",
                Turret.NECTAR.forwardOffsetInches, Turret.NECTAR.leftOffsetInches);
        params.kP = 0.015;
        params.kD = 0.0005;
        params.kS = 0.0;
        params.kV = kV;
        params.toleranceDegrees = 1.0;

        final double[] state = {0.0, 0.0}; // [degrees, commandedPower]
        final long[] clock = {0L};
        Turret turret = new Turret(
                params,
                Alliance.BLUE,
                () -> (((state[0] % 360.0) + 360.0) % 360.0) / 360.0 * Turret.ENCODER_MAX_VOLTAGE,
                p -> state[1] = p,
                p -> {},
                () -> clock[0]);
        turret.trackHive(Turret.Cell.FAR);

        // Verify t = 0 aim is near 0 deg (safe center of cable range).
        Pose initialPose = VirtualRobot.poseAt(0.0, VirtualMotion.SINE_WAVE, 60.0, 0.25, 60.0);
        turret.update(initialPose);
        assertTrue("Expected initial virtual aim near 0 deg, got " + turret.getTargetAngleDegrees(),
                Math.abs(turret.getTargetAngleDegrees()) < 15.0);

        TrackingStats stats = new TrackingStats();
        double dt = 0.02;
        for (int i = 1; i <= 250; i++) {
            clock[0] += (long) (dt * 1e9);
            double t = i * dt;
            Pose pose = VirtualRobot.poseAt(t, VirtualMotion.SINE_WAVE, 60.0, 0.25, 60.0);
            turret.update(pose);
            state[0] += state[1] * 300.0 * dt;
            if (t >= 1.0) {
                stats.record(turret.getErrorDegrees());
            }
        }
        return stats.getRmsErrorDeg();
    }
}
