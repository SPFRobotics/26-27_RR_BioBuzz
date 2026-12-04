package org.firstinspires.ftc.teamcode.Utilities;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.Utilities.OdomAim.Cell.*;
import static org.firstinspires.ftc.teamcode.Utilities.OdomAim.Status.*;
import static org.junit.Assert.*;

public class OdomAimTest {
    private static Pose pose(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    private static OdomAim.Config zeroOffsetConfig() {
        OdomAim.Config config = new OdomAim.Config();
        config.forwardOffsetInches = 0.0;
        config.leftOffsetInches = 0.0;
        return config;
    }

    @Test public void aimsAtAllianceHiveCellOnRobotsSideOfField() {
        OdomAim red = new OdomAim(Alliance.RED);
        OdomAim.AimResult r1 = red.update(pose(100, 30, 0));
        assertEquals(Alliance.RED, r1.targetAlliance);
        assertEquals(AUDIENCE, r1.targetCell);
        assertEquals(59.25, r1.targetX, 1e-9);
        assertEquals(55.55, r1.targetY, 1e-9);

        OdomAim.AimResult r2 = red.update(pose(40, 110, 0));
        assertEquals(Alliance.RED, r2.targetAlliance);
        assertEquals(FAR, r2.targetCell);
        assertEquals(59.25, r2.targetX, 1e-9);
        assertEquals(88.45, r2.targetY, 1e-9);

        OdomAim blue = new OdomAim(Alliance.BLUE);
        OdomAim.AimResult b1 = blue.update(pose(40, 30, 0));
        assertEquals(Alliance.BLUE, b1.targetAlliance);
        assertEquals(AUDIENCE, b1.targetCell);
        assertEquals(84.75, b1.targetX, 1e-9);
        assertEquals(55.55, b1.targetY, 1e-9);

        OdomAim.AimResult b2 = blue.update(pose(100, 110, 0));
        assertEquals(Alliance.BLUE, b2.targetAlliance);
        assertEquals(FAR, b2.targetCell);
        assertEquals(84.75, b2.targetX, 1e-9);
        assertEquals(88.45, b2.targetY, 1e-9);
    }

    @Test public void unknownAlliancePicksNearestHalfWithHysteresis() {
        for (Alliance alliance : new Alliance[]{Alliance.UNKNOWN, null}) {
            OdomAim aim = new OdomAim(alliance);
            assertEquals(59.25, aim.update(pose(30, 30, 0)).targetX, 1e-9);
            assertEquals(59.25, aim.update(pose(74.5, 30, 0)).targetX, 1e-9);
            assertEquals(84.75, aim.update(pose(75.5, 30, 0)).targetX, 1e-9);
            assertEquals(84.75, aim.update(pose(69.5, 30, 0)).targetX, 1e-9);
            assertEquals(59.25, aim.update(pose(68.5, 30, 0)).targetX, 1e-9);
        }
    }

    @Test public void cellSelectionUsesHysteresisAndSupportsExplicitOverride() {
        OdomAim aim = new OdomAim(Alliance.BLUE);
        assertEquals(FAR, aim.update(pose(100, 100, 0)).targetCell);
        assertEquals(FAR, aim.update(pose(100, 70, 0)).targetCell);
        assertEquals(AUDIENCE, aim.update(pose(100, 68.9, 0)).targetCell);
        assertEquals(AUDIENCE, aim.update(pose(100, 74, 0)).targetCell);
        assertEquals(FAR, aim.update(pose(100, 75.1, 0)).targetCell);

        aim.setRaisedCell(AUDIENCE);
        assertEquals(AUDIENCE, aim.getRaisedCell());
        assertEquals(AUDIENCE, aim.update(pose(100, 120, 0)).targetCell);
        assertEquals(55.55, aim.getResult().targetY, 1e-9);

        aim.setRaisedCell(FAR);
        assertEquals(FAR, aim.update(pose(100, 20, 0)).targetCell);
        assertEquals(88.45, aim.getResult().targetY, 1e-9);

        aim.setRaisedCell(null);
        assertEquals(AUDIENCE, aim.update(pose(100, 20, 0)).targetCell);
    }

    @Test public void aimsRightSideWithCorrectPedroSignsClampAndTolerance() {
        // Blue far cell is at (84.75, 88.45). Robot center at (84.75, 128.45) is directly north of it.
        // At heading 0 deg with zero offset, the robot's right side (-90 deg) points straight south.
        OdomAim aim = new OdomAim(zeroOffsetConfig(), Alliance.BLUE);

        OdomAim.AimResult aligned = aim.update(pose(84.75, 128.45, 0));
        assertEquals(ALIGNED, aligned.status);
        assertTrue(aligned.hasTarget());
        assertTrue(aligned.isAligned());
        assertEquals(40.0, aligned.distanceInches, 1e-9);
        assertEquals(0.0, aligned.errorDegrees, 1e-9);
        assertEquals(0.0, aligned.turnPower, 0.0);

        // Within ±1.5 deg tolerance is ALIGNED with 0 turn power.
        assertEquals(ALIGNED, aim.update(pose(84.75, 128.45, 1.5)).status);
        assertEquals(0.0, aim.getResult().turnPower, 0.0);
        assertEquals(ALIGNED, aim.update(pose(84.75, 128.45, -1.5)).status);
        assertEquals(0.0, aim.getResult().turnPower, 0.0);

        // Just outside tolerance is TRACKING.
        OdomAim.AimResult tracking = aim.update(pose(84.75, 128.45, 1.51));
        assertEquals(TRACKING, tracking.status);
        assertFalse(tracking.isAligned());

        // Robot turned +5 deg CCW of ideal -> right side points 5 deg CCW of goal -> turn CW (-).
        OdomAim.AimResult turnCw = aim.update(pose(84.75, 128.45, 5));
        assertEquals(TRACKING, turnCw.status);
        assertEquals(-5.0, turnCw.errorDegrees, 1e-9);
        assertEquals(-0.10, turnCw.turnPower, 1e-9);

        // Robot turned -5 deg CW of ideal -> right side points 5 deg CW of goal -> turn CCW (+).
        OdomAim.AimResult turnCcw = aim.update(pose(84.75, 128.45, -5));
        assertEquals(TRACKING, turnCcw.status);
        assertEquals(5.0, turnCcw.errorDegrees, 1e-9);
        assertEquals(0.10, turnCcw.turnPower, 1e-9);

        // Large errors clamp to ±maxTurnPower (0.30).
        assertEquals(-0.30, aim.update(pose(84.75, 128.45, 30)).turnPower, 1e-9);
        assertEquals(0.30, aim.update(pose(84.75, 128.45, -30)).turnPower, 1e-9);
    }

    @Test public void takesShorterTurnAcrossWrapBoundary() {
        OdomAim aim = new OdomAim(zeroOffsetConfig(), Alliance.BLUE);
        // Directly south of blue audience cell (84.75, 55.55) -> ideal heading is 180 deg.
        OdomAim.AimResult nearPos = aim.update(pose(84.75, 15.55, 170));
        assertEquals(10.0, nearPos.errorDegrees, 1e-9);
        assertEquals(0.20, nearPos.turnPower, 1e-9);

        OdomAim.AimResult nearNeg = aim.update(pose(84.75, 15.55, -170));
        assertEquals(-10.0, nearNeg.errorDegrees, 1e-9);
        assertEquals(-0.20, nearNeg.turnPower, 1e-9);
    }

    @Test public void closedLoopRotationConvergesToPointRightSideAtGoalFromAnywhere() {
        OdomAim.Config defaults = new OdomAim.Config();
        for (Alliance alliance : new Alliance[]{Alliance.RED, Alliance.BLUE}) {
            OdomAim aim = new OdomAim(alliance);
            for (double x : new double[]{20, 72, 124}) {
                for (double y : new double[]{20, 124}) {
                    for (double startHeading : new double[]{-170, -60, 0, 95, 180}) {
                        double heading = startHeading;
                        for (int i = 0; i < 200; i++) {
                            OdomAim.AimResult r = aim.update(pose(x, y, heading));
                            heading += r.turnPower * 10.0;
                        }
                        OdomAim.AimResult finalResult = aim.update(pose(x, y, heading));
                        assertEquals("Did not align from (" + x + "," + y + ") h=" + startHeading,
                                ALIGNED, finalResult.status);
                        assertEquals(0.0, finalResult.turnPower, 0.0);
                        double headingRad = Math.toRadians(heading);
                        double originX = x + defaults.forwardOffsetInches * Math.cos(headingRad)
                                - defaults.leftOffsetInches * Math.sin(headingRad);
                        double originY = y + defaults.forwardOffsetInches * Math.sin(headingRad)
                                + defaults.leftOffsetInches * Math.cos(headingRad);
                        double launchRad = Math.toRadians(heading - 90.0);
                        double projX = originX + finalResult.distanceInches * Math.cos(launchRad);
                        double projY = originY + finalResult.distanceInches * Math.sin(launchRad);
                        assertEquals(finalResult.targetX, projX, 2.5);
                        assertEquals(finalResult.targetY, projY, 2.5);
                    }
                }
            }
        }
    }

    @Test public void twoTipShootingPosesAimRightSideNearGoalWithDefaultConfig() {
        OdomAim blue = new OdomAim(Alliance.BLUE);
        assertTrue(Math.abs(blue.update(pose(89.8739, 132.3744, 0)).errorDegrees) < 3.0);
        assertTrue(Math.abs(blue.update(pose(82, 11.4285, 180)).errorDegrees) < 3.0);

        OdomAim red = new OdomAim(Alliance.RED);
        assertTrue(Math.abs(red.update(pose(54.1261, 11.6256, 180)).errorDegrees) < 3.0);
        assertTrue(Math.abs(red.update(pose(62, 132.5715, 0)).errorDegrees) < 3.0);
    }

    @Test public void releaseImmediatelyRestoresManualTurnAndPrecisionScalesEitherMode() {
        OdomAim aim = new OdomAim(zeroOffsetConfig(), Alliance.BLUE);
        aim.update(pose(84.75, 128.45, 30));
        assertEquals(-0.30, aim.driveTurn(true, 0.8, 1), 1e-9);
        assertEquals(-0.105, aim.driveTurn(true, 0.8, 0.35), 1e-9);
        assertEquals(0.8, aim.driveTurn(false, 0.8, 1), 1e-9);
        assertEquals(0.28, aim.driveTurn(false, 0.8, 0.35), 1e-9);

        aim.update(null);
        assertEquals(0.0, aim.driveTurn(true, 1, 1), 0.0);
        assertEquals(-0.4, aim.driveTurn(false, -0.4, 1), 0.0);
    }

    @Test public void configurableShooterAngleTrimAndOffsetsWork() {
        OdomAim.Config front = zeroOffsetConfig();
        front.shooterAngleDegrees = 0.0;
        front.aimTrimDegrees = 3.0;
        OdomAim aim = new OdomAim(front, Alliance.BLUE);
        // Directly south of blue audience cell (84.75, 55.55); facing +Y (90 deg) points front at goal.
        OdomAim.AimResult r = aim.update(pose(84.75, 15.55, 90));
        assertEquals(3.0, r.errorDegrees, 1e-9);
        assertEquals(0.06, r.turnPower, 1e-9);
    }

    @Test public void handlesMissingInvalidPosesAtTargetSupplierAndReset() {
        Pose[] currentPose = { null };
        OdomAim aim = new OdomAim(() -> currentPose[0], zeroOffsetConfig(), Alliance.BLUE);
        assertEquals(Alliance.BLUE, aim.getAlliance());

        // Before update: NO_POSE, zero turn, manual preserved.
        assertEquals(NO_POSE, aim.getResult().status);
        assertFalse(aim.getResult().hasTarget());
        assertEquals(0.0, aim.driveTurn(true, 1.0, 1.0), 0.0);
        assertEquals(0.6, aim.driveTurn(false, 0.6, 1.0), 0.0);

        // Supplier returns null -> NO_POSE.
        assertEquals(NO_POSE, aim.update().status);

        // Valid pose via supplier works.
        currentPose[0] = pose(84.75, 128.45, 10);
        assertEquals(TRACKING, aim.update().status);
        assertEquals(-0.20, aim.getResult().turnPower, 1e-9);

        // Invalid poses immediately clear turn.
        Pose[] bad = {
                new Pose(Double.NaN, 100, 0),
                new Pose(100, Double.NaN, 0),
                new Pose(100, 100, Double.NaN),
                new Pose(Double.POSITIVE_INFINITY, 100, 0),
        };
        for (Pose p : bad) {
            OdomAim.AimResult r = aim.update(p);
            assertEquals(INVALID_POSE, r.status);
            assertFalse(r.hasTarget());
            assertEquals(0.0, r.turnPower, 0.0);
            assertEquals(0.0, aim.driveTurn(true, 1.0, 1.0), 0.0);
        }

        // Standing directly on the target point -> NO_TARGET, zero turn.
        OdomAim.AimResult onTarget = aim.update(pose(84.75, 88.45, 0));
        assertEquals(NO_TARGET, onTarget.status);
        assertFalse(onTarget.hasTarget());
        assertEquals(0.0, onTarget.turnPower, 0.0);

        // Reset clears result back to NO_POSE.
        aim.reset();
        assertEquals(NO_POSE, aim.getResult().status);
        assertEquals(0.0, aim.getResult().turnPower, 0.0);

        // No-supplier instance calling no-arg update() returns NO_POSE safely.
        OdomAim noSupplier = new OdomAim(Alliance.RED);
        assertEquals(NO_POSE, noSupplier.update().status);
    }

    @Test public void rejectsInvalidConfigs() {
        assertInvalidConfig(null);
        assertInvalidConfig(c -> c.turnGain = -0.01);
        assertInvalidConfig(c -> c.turnGain = Double.NaN);
        assertInvalidConfig(c -> c.maxTurnPower = -0.1);
        assertInvalidConfig(c -> c.maxTurnPower = 1.1);
        assertInvalidConfig(c -> c.toleranceDegrees = -1);
        assertInvalidConfig(c -> c.shooterAngleDegrees = Double.NaN);
        assertInvalidConfig(c -> c.forwardOffsetInches = Double.POSITIVE_INFINITY);
        assertInvalidConfig(c -> c.leftOffsetInches = Double.NaN);
        assertInvalidConfig(c -> c.aimTrimDegrees = Double.NaN);
        assertInvalidConfig(c -> c.hiveOffsetInches = -1);
        assertInvalidConfig(c -> c.cellAimOffsetInches = -1);
        assertInvalidConfig(c -> c.sideHysteresisInches = -1);
    }

    private static void assertInvalidConfig(java.util.function.Consumer<OdomAim.Config> mutator) {
        OdomAim.Config cfg = mutator == null ? null : new OdomAim.Config();
        if (mutator != null) mutator.accept(cfg);
        try {
            new OdomAim(cfg, Alliance.BLUE);
            fail("Expected IllegalArgumentException");
        } catch (IllegalArgumentException expected) {
            // expected
        }
    }
}
