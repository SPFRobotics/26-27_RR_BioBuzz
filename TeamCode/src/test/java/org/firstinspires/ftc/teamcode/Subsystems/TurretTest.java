package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;
import org.junit.Test;
import static org.junit.Assert.*;

public class TurretTest {
    private static final double LOOP_SECONDS = 0.02;

    private static double voltageForDegrees(double degrees, Turret.Params params) {
        double deltaDegrees = (degrees - params.homeAngleDegrees) * (params.encoderReversed ? -1.0 : 1.0);
        double volts = params.homeVoltage + deltaDegrees / 360.0 * params.encoderMaxVoltage;
        return ((volts % params.encoderMaxVoltage) + params.encoderMaxVoltage) % params.encoderMaxVoltage;
    }

    private static class Fixture {
        final Turret.Params params;
        final Turret turret;
        double physicalDegrees;
        double voltage;
        double power1 = Double.NaN;
        double power2 = Double.NaN;
        long nanos;

        Fixture(Turret.Params params, Alliance alliance) {
            this.params = params;
            this.voltage = voltageForDegrees(0.0, params);
            turret = new Turret(params, alliance, () -> voltage,
                    p -> power1 = p, p -> power2 = p, () -> nanos);
        }

        // Fresh copies of the shipped offsets, so a test can retune without touching the statics.
        static Fixture nectar(Alliance alliance) {
            return new Fixture(new Turret.Params("Nectar",
                    Turret.NECTAR.forwardOffsetInches, Turret.NECTAR.leftOffsetInches), alliance);
        }

        static Fixture pollen(Alliance alliance) {
            return new Fixture(new Turret.Params("Pollen",
                    Turret.POLLEN.forwardOffsetInches, Turret.POLLEN.leftOffsetInches), alliance);
        }

        double logicalPower() {
            return params.servo1Reversed ? -power1 : power1;
        }

        void turnTo(double degrees) {
            physicalDegrees = degrees;
            voltage = voltageForDegrees(degrees, params);
        }

        void update(Pose pose) {
            nanos += (long) (LOOP_SECONDS * 1e9);
            turret.update(pose);
        }

        // Model the servos turning the turret counter-clockwise at 300 deg/s per unit logical power.
        void drive(Pose pose, int loops) {
            for (int i = 0; i < loops; i++) {
                update(pose);
                physicalDegrees += logicalPower() * 300.0 * LOOP_SECONDS;
                voltage = voltageForDegrees(physicalDegrees, params);
            }
        }
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    private static void assertTarget(Alliance alliance, Pose robot, double x, double y) {
        Fixture f = Fixture.nectar(alliance);
        f.update(robot);
        assertEquals(x, f.turret.getTargetX(), 1e-9);
        assertEquals(y, f.turret.getTargetY(), 1e-9);
    }

    @Test public void nectarSitsBackLeftAndPollenBackRightOfTheRobotCenter() {
        // Place each turret pivot directly on the blue top opening's x = 83.5 at heading zero.
        Fixture nectar = Fixture.nectar(Alliance.BLUE);
        Fixture pollen = Fixture.pollen(Alliance.BLUE);
        nectar.turret.trackHive();
        pollen.turret.trackHive();
        nectar.update(pose(87.73, 120, 0));
        pollen.update(pose(88.15, 120, 0));
        assertEquals(-90, nectar.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(-90, pollen.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(37.60, nectar.turret.getDistanceToTarget(), 1e-9);
        assertEquals(29.10, pollen.turret.getDistanceToTarget(), 1e-9);
    }

    @Test public void turretOffsetsRotateWithTheRobot() {
        // Facing -x puts each turret pivot on the blue top opening's centerline (x = 83.5).
        Fixture nectar = Fixture.nectar(Alliance.BLUE);
        Fixture pollen = Fixture.pollen(Alliance.BLUE);
        nectar.turret.trackHive();
        pollen.turret.trackHive();
        nectar.update(pose(79.27, 129, 180));
        pollen.update(pose(78.85, 129, 180));
        assertEquals(90, nectar.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(90, pollen.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(38.10, nectar.turret.getDistanceToTarget(), 1e-9);
        assertEquals(46.60, pollen.turret.getDistanceToTarget(), 1e-9);

        // Facing +y puts each pivot at the blue top opening's y = 86.65.
        nectar.update(pose(100, 90.88, 90));
        pollen.update(pose(100, 91.30, 90));
        assertEquals(90, nectar.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(90, pollen.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(12.25, nectar.turret.getDistanceToTarget(), 1e-9);
        assertEquals(20.75, pollen.turret.getDistanceToTarget(), 1e-9);
    }

    @Test public void aimsAtTheAllianceHiveCellOnTheRobotsSideOfTheField() {
        // The alliance picks the hive even from the other alliance's half of the field.
        assertTarget(Alliance.RED, pose(100, 30, 0), 58.0, 54.85);
        assertTarget(Alliance.RED, pose(40, 110, 0), 58.0, 86.65);
        assertTarget(Alliance.BLUE, pose(40, 30, 0), 83.5, 54.85);
        assertTarget(Alliance.BLUE, pose(100, 110, 0), 83.5, 86.65);
    }

    @Test public void launchingAlongTheAimAngleReachesTheTargetFromAnywhere() {
        for (Alliance alliance : new Alliance[]{Alliance.RED, Alliance.BLUE}) {
            for (double x : new double[]{9, 40, 72, 101, 135}) {
                for (double y : new double[]{9, 40, 101, 135}) {
                    for (double heading : new double[]{-170, -90, -30, 0, 45, 90, 135, 180, 400}) {
                        for (Fixture f : new Fixture[]{Fixture.nectar(alliance), Fixture.pollen(alliance)}) {
                            f.turret.trackHive();
                            f.update(pose(x, y, heading));
                            double h = Math.toRadians(heading);
                            double turretX = x + f.params.forwardOffsetInches * Math.cos(h)
                                    - f.params.leftOffsetInches * Math.sin(h);
                            double turretY = y + f.params.forwardOffsetInches * Math.sin(h)
                                    + f.params.leftOffsetInches * Math.cos(h);
                            double launch = h + Math.toRadians(f.turret.getTargetAngleDegrees());
                            double distance = f.turret.getDistanceToTarget();
                            assertEquals(alliance == Alliance.RED ? 58.0 : 83.5, turretX + distance * Math.cos(launch), 1e-6);
                            assertEquals(y < 70.75 ? 54.85 : 86.65, turretY + distance * Math.sin(launch), 1e-6);
                        }
                    }
                }
            }
        }
    }

    @Test public void theTwoTipAutoShootingPosesAimOutTheRobotsRightSide() {
        // The fixed launchers fire out the robot's right side, so each pose the TwoTip autos
        // shoot from already points that side at the hive cell the turret should pick.
        assertShootsRight(Alliance.BLUE, pose(89.8739, 132.3744, 0), 83.5, 86.65);
        assertShootsRight(Alliance.BLUE, pose(82, 11.4285, 180), 83.5, 54.85);
        assertShootsRight(Alliance.RED, pose(54.1261, 11.6256, 180), 58.0, 54.85);
        assertShootsRight(Alliance.RED, pose(62, 132.5715, 0), 58.0, 86.65);
    }

    private static void assertShootsRight(Alliance alliance, Pose robot, double x, double y) {
        for (Fixture f : new Fixture[]{Fixture.nectar(alliance), Fixture.pollen(alliance)}) {
            f.turret.trackHive();
            f.update(robot);
            assertEquals(x, f.turret.getTargetX(), 1e-9);
            assertEquals(y, f.turret.getTargetY(), 1e-9);
            assertEquals(-90, f.turret.getTargetAngleDegrees(), 5);
        }
    }

    @Test public void targetCellOnlyChangesOnceTheRobotIsClearlyPastThePivotLine() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.update(pose(100, 100, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
        f.update(pose(100, 68.75, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
        f.update(pose(100, 67.65, 0));
        assertEquals(54.85, f.turret.getTargetY(), 1e-9);
        f.update(pose(100, 72.75, 0));
        assertEquals(54.85, f.turret.getTargetY(), 1e-9);
        f.update(pose(100, 73.85, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
    }

    @Test public void trackingTheRaisedEntranceFollowsTipsInsteadOfRobotPosition() {
        Fixture f = Fixture.nectar(Alliance.RED);
        f.turret.trackHive(Turret.Cell.FAR);
        f.update(pose(50, 120, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
        Pose acrossMidfield = pose(50, 20, 135);
        f.update(acrossMidfield);
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
        double previousAim = f.turret.getTargetAngleDegrees();

        f.turret.trackHive(Turret.Cell.AUDIENCE);
        f.update(acrossMidfield);
        assertEquals(54.85, f.turret.getTargetY(), 1e-9);
        assertNotEquals(previousAim, f.turret.getTargetAngleDegrees(), 1e-9);

        f.turret.trackHive();
        f.update(pose(50, 120, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
    }

    @Test public void withoutAnAllianceItAimsAtTheHiveOnTheRobotsHalf() {
        for (Alliance alliance : new Alliance[]{Alliance.UNKNOWN, null}) {
            Fixture f = Fixture.nectar(alliance);
            f.update(pose(30, 30, 0));
            assertEquals(58.0, f.turret.getTargetX(), 1e-9);
            f.update(pose(72, 30, 0));
            assertEquals(58.0, f.turret.getTargetX(), 1e-9);
            f.update(pose(110, 30, 0));
            assertEquals(83.5, f.turret.getTargetX(), 1e-9);
        }
    }

    @Test public void staysUnpoweredUntilToldToAim() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
        for (int i = 0; i < 5; i++) {
            f.update(pose(100, 110, 0));
            assertEquals(0, f.power1, 0);
            assertEquals(0, f.power2, 0);
        }
        assertFalse(f.turret.isAimed());
        assertTrue(Double.isNaN(f.turret.getTargetAngleDegrees()));
        // The distance is still live, so the flywheels can be set up before the turret moves.
        assertEquals(Math.hypot(83.5 - 95.77, 86.65 - 114.25), f.turret.getDistanceToTarget(), 1e-9);
    }

    @Test public void turnsToTheHiveAndStopsOnceAimed() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        Pose robot = pose(87.73, 120, 0);
        f.turret.trackHive();
        assertFalse(f.turret.isAimed());
        f.update(robot);
        assertEquals(-90, f.turret.getErrorDegrees(), 1e-9);
        assertTrue(f.power1 < 0);
        assertEquals(f.power1, f.power2, 0);
        assertFalse(f.turret.isAimed());

        f.drive(robot, 100);
        assertTrue(f.turret.isAimed());
        assertEquals(-90, f.turret.getAngleDegrees(), f.params.toleranceDegrees);
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
    }

    @Test public void keepsTheHiveInItsSightsWhileTheRobotSpinsAndDrives() {
        Fixture f = Fixture.pollen(Alliance.RED);
        f.params.kV = 1.0 / 300.0;
        f.turret.trackHive();
        f.drive(pose(30, 110, 0), 100);
        assertTrue(f.turret.isAimed());
        // 45 deg/s of spin while strafing along the far wall.
        for (int i = 1; i <= 200; i++) {
            f.drive(pose(30 + 0.2 * i, 110, 0.9 * i), 1);
            assertTrue("error " + f.turret.getErrorDegrees() + " at loop " + i,
                    Math.abs(f.turret.getErrorDegrees()) < 5);
        }
    }

    @Test public void takesTheShorterWayAroundThroughTheBack() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.turnTo(170);
        f.turret.holdAngle(-170);
        f.update(pose(100, 110, 0));
        assertEquals(20, f.turret.getErrorDegrees(), 0.05);
        assertTrue(f.power1 > 0);

        f.drive(pose(100, 110, 0), 100);
        assertTrue(f.turret.isAimed());
        // It kept going counter-clockwise past 180 rather than unwinding through zero.
        assertEquals(190, f.physicalDegrees, f.params.toleranceDegrees);
        assertEquals(-170, f.turret.getAngleDegrees(), f.params.toleranceDegrees);
    }

    @Test public void anyNumberOfFullTurnsIsTheSameDirection() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.turnTo(170 + 3 * 360);
        f.turret.holdAngle(-170);
        f.update(pose(100, 110, 0));
        assertEquals(170, f.turret.getAngleDegrees(), 0.05);
        assertEquals(20, f.turret.getErrorDegrees(), 0.05);
        f.turnTo(170 - 5 * 360);
        f.update(pose(100, 110, 0));
        assertEquals(170, f.turret.getAngleDegrees(), 0.05);
        assertEquals(20, f.turret.getErrorDegrees(), 0.05);
    }

    @Test public void holdAngleIgnoresWhereTheRobotIs() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.turret.holdAngle(45);
        f.drive(pose(100, 110, 0), 100);
        assertTrue(f.turret.isAimed());
        f.update(pose(20, 20, 135));
        assertEquals(45, f.turret.getTargetAngleDegrees(), 0);
        assertTrue(f.turret.isAimed());
        assertEquals(0, f.power1, 0);

        // A held angle needs no odometry at all, so it still works if the pose is lost.
        f.turret.holdAngle(-90);
        f.drive(null, 100);
        assertTrue(f.turret.isAimed());
        assertEquals(-90, f.turret.getAngleDegrees(), f.params.toleranceDegrees);
    }

    @Test public void switchingFromAHeldAngleToTheHiveStartsAFreshAim() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        Pose robot = pose(87.73, 120, 0);
        f.turret.holdAngle(45);
        f.drive(robot, 100);
        assertTrue(f.turret.isAimed());

        // Being on the held angle says nothing about the hive, which is 135 degrees away.
        f.params.kP = 0;
        f.params.kD = 0;
        f.params.kS = 0;
        f.params.kV = 0.004;
        f.turret.trackHive();
        assertFalse(f.turret.isAimed());
        f.update(robot);
        assertEquals(-135, f.turret.getErrorDegrees(), f.params.toleranceDegrees);
        // Nor is the jump between the two targets motion for the feedforward to chase.
        assertEquals(0, f.power1, 0);
    }

    @Test public void reversalFlagsFlipEachServoIndependently() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.servo2Reversed = true;
        f.turret.holdAngle(90);
        f.update(pose(100, 110, 0));
        assertTrue(f.power1 > 0);
        assertEquals(-f.power1, f.power2, 0);

        f.params.servo1Reversed = true;
        f.params.servo2Reversed = false;
        f.update(pose(100, 110, 0));
        assertTrue(f.power1 < 0);
        assertEquals(-f.power1, f.power2, 0);
    }

    @Test public void encoderDirectionAndHomeVoltageComputeAbsoluteAngle() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.voltage = 0.825; // 1/4 of 3.3 V = +90 deg
        f.update(pose(100, 110, 0));
        assertEquals(90, f.turret.getAngleDegrees(), 1e-9);

        f.params.encoderReversed = true;
        f.update(pose(100, 110, 0));
        assertEquals(-90, f.turret.getAngleDegrees(), 1e-9);

        // Non-zero home voltage wraps seamlessly across the 0 V <-> 3.3 V seam.
        f.params.encoderReversed = false;
        f.params.homeVoltage = 2.475; // 270 deg raw is home
        f.voltage = 0.0; // +90 deg CCW past 2.475 V across the 3.3 V seam
        f.update(pose(100, 110, 0));
        assertEquals(90, f.turret.getAngleDegrees(), 1e-9);

        f.voltage = 1.65; // -90 deg CW behind 2.475 V
        f.update(pose(100, 110, 0));
        assertEquals(-90, f.turret.getAngleDegrees(), 1e-9);
    }

    @Test public void crossingTheAnalogSeamSpinsContinuouslyForever() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.homeVoltage = 0.0;
        // Start at 350 deg (~3.208 V) and command +20 deg across the 3.3 V -> 0 V seam to +10 deg.
        f.turnTo(350);
        f.turret.holdAngle(10);
        f.update(pose(100, 110, 0));
        assertEquals(-10, f.turret.getAngleDegrees(), 1e-6);
        assertEquals(20, f.turret.getErrorDegrees(), 1e-6);
        assertTrue(f.power1 > 0);

        f.drive(pose(100, 110, 0), 100);
        assertTrue(f.turret.isAimed());
        assertEquals(370, f.physicalDegrees, f.params.toleranceDegrees);
        assertEquals(10, f.turret.getAngleDegrees(), f.params.toleranceDegrees);
    }

    @Test public void zeroCapturesCurrentVoltageAsHomeAngleAndRejectsInvalidVoltage() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.homeAngleDegrees = -90;
        f.voltage = 1.234;
        assertTrue(f.turret.zero());
        assertEquals(1.234, f.params.homeVoltage, 1e-9);
        assertEquals(-90, f.turret.getAngleDegrees(), 1e-9);

        // Moving +0.825 V (+90 deg) from captured home moves from -90 deg to 0 deg.
        f.voltage = 1.234 + 0.825;
        f.update(pose(100, 110, 0));
        assertEquals(0, f.turret.getAngleDegrees(), 1e-9);

        // Invalid voltage must fail zero() without corrupting homeVoltage.
        f.voltage = 3.5;
        assertFalse(f.turret.zero());
        assertEquals(1.234, f.params.homeVoltage, 1e-9);
    }

    @Test public void aNewOpModeKnowsAbsoluteAngleWithoutZeroing() {
        Turret.Params calibrated = new Turret.Params("Nectar",
                Turret.NECTAR.forwardOffsetInches, Turret.NECTAR.leftOffsetInches);
        calibrated.homeVoltage = 0.825;

        Fixture auto = new Fixture(calibrated, Alliance.BLUE);
        auto.turret.holdAngle(-90);
        auto.drive(pose(100, 110, 0), 100);
        assertTrue(auto.turret.isAimed());

        // A fresh Turret with the same homeVoltage immediately knows the absolute angle.
        Fixture teleOp = new Fixture(calibrated, Alliance.BLUE);
        teleOp.voltage = auto.voltage;
        teleOp.update(pose(100, 110, 0));
        assertEquals(auto.turret.getAngleDegrees(), teleOp.turret.getAngleDegrees(), 1e-9);
        assertEquals(0, teleOp.power1, 0);
    }

    @Test public void invalidAnalogVoltageStopsServosAndEndpointMarginClampsCleanly() {
        // Endpoint margin (-50 mV .. +50 mV past [0, 3.3] V) clamps cleanly to 0 deg.
        assertEquals(0, Turret.voltageToAngleDegrees(-0.02, 0.0, 0.0, false), 1e-9);
        assertEquals(0, Turret.voltageToAngleDegrees(3.33, 0.0, 0.0, false), 1e-9);

        for (double badVoltage : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -0.1, 3.4}) {
            Fixture f = Fixture.nectar(Alliance.BLUE);
            f.turret.holdAngle(90);
            f.voltage = 0.0;
            f.update(pose(100, 110, 0));
            assertTrue(f.power1 > 0);

            f.voltage = badVoltage;
            f.update(pose(100, 110, 0));
            assertEquals(0, f.power1, 0);
            assertEquals(0, f.power2, 0);
            assertFalse(f.turret.isAimed());
            assertTrue(Double.isNaN(f.turret.getAngleDegrees()));

            // Valid voltage resumes cleanly.
            f.voltage = 0.0;
            f.update(pose(100, 110, 0));
            assertTrue(f.power1 > 0);
        }
    }

    @Test public void aBadPoseStopsTheServosInsteadOfSendingThemNaN() {
        Pose good = pose(100, 110, 0);
        Pose[] bad = {
                null,
                new Pose(Double.NaN, 110, 0),
                new Pose(100, Double.NaN, 0),
                new Pose(100, 110, Double.NaN),
                new Pose(Double.POSITIVE_INFINITY, 110, 0),
        };
        for (Pose pose : bad) {
            Fixture f = Fixture.nectar(Alliance.BLUE);
            f.turret.trackHive();
            f.update(good);
            assertTrue(f.power1 != 0);
            double distance = f.turret.getDistanceToTarget();

            f.update(pose);
            assertEquals(0, f.power1, 0);
            assertEquals(0, f.power2, 0);
            assertFalse(f.turret.isAimed());
            assertEquals(distance, f.turret.getDistanceToTarget(), 0);

            f.update(good);
            assertTrue(f.power1 != 0);
        }
    }

    @Test public void brokenTuningValuesNeverReachTheServos() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.turret.holdAngle(90);
        f.params.kP = Double.NaN;
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);

        f.params.kP = 0.015;
        f.params.maxPower = Double.NaN;
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);

        f.params.maxPower = 5;
        f.update(pose(100, 110, 0));
        assertEquals(1, f.power1, 0);

        f.params.homeVoltage = Double.NaN;
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);

        f.params.homeVoltage = 5.0;
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
    }

    @Test public void maxPowerLimitsTheCommand() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.maxPower = 0.2;
        f.turret.holdAngle(-120);
        f.update(pose(100, 110, 0));
        assertEquals(-0.2, f.power1, 0);
        assertEquals(-0.2, f.turret.getCommandedPower(), 0);
    }

    @Test public void stopCutsPowerAndUpdateDoesNotRestartIt() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.turret.trackHive();
        f.update(pose(100, 110, 0));
        assertTrue(f.power1 != 0);

        f.turret.stop();
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);
        assertFalse(f.turret.isAimed());
    }

    @Test public void feedforwardLeadsTheTurretAgainstRobotRotation() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.kV = 0.004;
        f.turret.trackHive();
        f.update(pose(100, 110, 0));
        double previousTarget = f.turret.getTargetAngleDegrees();
        // The robot turns counter-clockwise at 50 deg/s while the turret is held on target,
        // so feedback is silent and only the feedforward speaks.
        for (int i = 1; i <= 20; i++) {
            f.turnTo(previousTarget);
            // Asking again every loop must not restart the rate estimate.
            f.turret.trackHive();
            f.update(pose(100, 110, i));
            double target = f.turret.getTargetAngleDegrees();
            assertTrue(f.turret.isAimed());
            assertTrue(f.power1 < 0);
            assertEquals(0.004 * (target - previousTarget) / LOOP_SECONDS, f.power1, 1e-9);
            previousTarget = target;
        }
    }

    @Test public void derivativeDampsTheApproachButNeverKicksOnANewTarget() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.kP = 0;
        f.params.kS = 0;
        f.params.kD = 0.001;
        f.turret.holdAngle(30);
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);

        // Closing 10 degrees in one loop is -500 deg/s of error, so the damping pushes back.
        f.turnTo(10);
        f.turret.holdAngle(30);
        f.update(pose(100, 110, 0));
        assertEquals(-0.5, f.power1, 0.01);

        f.turret.holdAngle(-150);
        f.update(pose(100, 110, 0));
        assertEquals(0, f.power1, 0);
    }

    @Test public void changingCellsIsNotMistakenForTargetMotion() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.kV = 0.004;
        f.params.kP = 0;
        f.params.kD = 0;
        f.params.kS = 0;
        f.turret.trackHive();
        f.update(pose(100, 100, 0));
        f.update(pose(100, 68.15, 0));
        f.update(pose(100, 67.95, 0));
        assertEquals(86.65, f.turret.getTargetY(), 1e-9);
        assertTrue(f.power1 != 0);
        // Crossing the hysteresis line swings the aim by more than 100 degrees in one loop.
        f.update(pose(100, 67.65, 0));
        assertEquals(54.85, f.turret.getTargetY(), 1e-9);
        assertEquals(0, f.power1, 0);
    }

    @Test public void largePollenTurnUsesTunedPowerAndSettlesAcrossTheEncoderSeam() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        f.turnTo(170);
        f.turret.holdAngle(-65);

        f.update(null);
        assertEquals(125, f.turret.getErrorDegrees(), 1e-9);
        assertFalse(f.turret.isAimed());
        double expectedStart = f.params.kS + f.params.maxPowerAccelPerSec * LOOP_SECONDS;
        assertEquals(expectedStart, f.logicalPower(), 1e-9);
        assertEquals(f.power1, f.power2, 0);
        f.drive(null, 105);
        assertTrue(f.turret.isAimed());
        assertEquals(295, f.physicalDegrees, Turret.POLLEN.toleranceDegrees);
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
    }

    @Test public void pollenCellHandoffStartsImmediatelyAndRampsSmoothly() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        f.turret.trackHive();
        f.update(pose(98, 100, 0));
        Pose before = pose(98, 67.95, 0);
        f.update(before);
        f.turnTo(f.turret.getTargetAngleDegrees());
        f.nanos += 500_000_000L;
        f.update(before);

        Pose after = pose(98, 67.65, 0);
        f.update(after);
        double error = f.turret.getErrorDegrees();
        assertTrue(Math.abs(error) > 100);
        double expectedStart = f.params.kS + f.params.maxPowerAccelPerSec * LOOP_SECONDS;
        assertEquals(Math.copySign(expectedStart, error), f.logicalPower(), 1e-9);
        assertEquals(f.power1, f.power2, 0);
    }

    @Test public void pollenKeepsTurningWhenTheAimCrossesTheHalfTurnBoundary() {
        Turret.Params params = new Turret.Params("Centered", 0, 0);
        Fixture f = new Fixture(params, Alliance.BLUE);
        double hiveX = Turret.BLUE_TOP.x;
        f.turret.trackHive();
        f.update(pose(hiveX, 110, 91));
        assertEquals(179, f.turret.getErrorDegrees(), 1e-9);

        f.update(pose(hiveX, 110, 87));
        assertEquals(-177, f.turret.getErrorDegrees(), 1e-9);
        assertTrue(f.power1 > 0);
    }

    @Test public void pollenUsesItsMeasuredVoltageSpanAcrossTheAnalogWrap() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        f.voltage = 3.180;
        f.update(null);
        assertEquals(3.183, f.params.encoderMaxVoltage, 1e-9);
        double beforeWrap = f.turret.getAngleDegrees();

        f.voltage = 0.003;
        f.update(null);
        double expectedStep = (f.params.encoderReversed ? -1.0 : 1.0) * 0.006 * 360.0 / 3.183;
        assertEquals(expectedStep,
                Turret.wrapDegrees(f.turret.getAngleDegrees() - beforeWrap), 1e-9);
    }

    @Test public void pollenRejectsAWrapSpikeAndStopsIfItPersists() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        double seamAngle = Turret.voltageToAngleDegrees(3.180, Turret.POLLEN);
        f.turret.holdAngle(Turret.wrapDegrees(seamAngle + 30));
        f.voltage = 3.180;
        f.update(null);
        double before = f.turret.getAngleDegrees();

        f.voltage = 2.48;
        f.update(null);
        assertEquals(before, f.turret.getAngleDegrees(), 0);
        assertEquals(1, f.turret.getRejectedEncoderSamples());
        f.update(null);
        assertEquals(0, f.power1, 0);

        // Leaving a mid-scale reading in place must not eventually re-enable the servos.
        for (int i = 0; i < 10; i++) {
            f.update(null);
            assertEquals(0, f.power1, 0);
            assertEquals(0, f.power2, 0);
        }

        f.voltage = 0.004;
        f.update(null);
        assertEquals(Turret.voltageToAngleDegrees(0.004, Turret.POLLEN),
                f.turret.getAngleDegrees(), 1e-9);
        assertTrue(f.logicalPower() > 0);
    }

    @Test public void pollenRampsConsistentlyAcrossAllLargeStepsWithoutDiscontinuity() {
        for (int direction : new int[]{-1, 1}) {
            for (int step : new int[]{90, 99, 100, 101, 110, 120, 150, 179}) {
                Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
                double targetPower = Math.min(1.0, f.params.kP * step + f.params.kS);
                double previous = 0.0;
                for (int i = 0; i < 10; i++) {
                    f.turret.holdAngle(direction * step);
                    f.update(null);
                    double along = direction * f.logicalPower();
                    assertTrue(along >= previous - 1e-9);
                    assertTrue(along <= targetPower + 1e-9);
                    previous = along;
                    assertEquals(f.power1, f.power2, 0);
                }
                assertEquals(direction * targetPower, f.logicalPower(), 1e-9);
            }
        }
    }

    @Test public void pollenHoldsPowerForOneSpikeAndUsesTheWholeGapForDamping() {
        for (int direction : new int[]{-1, 1}) {
            Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
            f.turret.holdAngle(direction * 20);
            f.turnTo(-direction * 12);
            f.update(null);
            f.turnTo(-direction * 6);
            f.update(null);
            double before = f.power1;
            f.voltage = 1.6; // ADC in the middle of resetting at the seam
            f.update(null);
            assertEquals(1, f.turret.getRejectedEncoderSamples());
            assertEquals(before, f.power1, 0);
            f.turnTo(direction * 6);
            f.update(null);
            // Damping should match a clean 40 ms interval spanning the same 12 degrees.
            Fixture clean = new Fixture(Turret.POLLEN, Alliance.BLUE);
            clean.turret.holdAngle(direction * 20);
            clean.turnTo(-direction * 12);
            clean.update(null);
            clean.turnTo(-direction * 6);
            clean.update(null);
            clean.nanos += 20_000_000L;
            clean.turnTo(direction * 6);
            clean.update(null);
            assertEquals(clean.power1, f.power1, 1e-9);
            assertTrue(direction * f.logicalPower() > 0);
            assertEquals(direction * 6, f.turret.getAngleDegrees(), 1e-9);
        }
    }

    @Test public void pollenBrakesProgressivelyAcrossZero() {
        for (int direction : new int[]{-1, 1}) {
            Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
            // Simulate 400 deg/s across the analog seam.
            boolean braking = false;
            double previous = 0.0;
            for (int i = 0; i <= 14; i++) {
                f.turnTo(direction * (-80 + 8 * i));
                f.turret.holdAngle(direction * 95);
                f.update(null);
                double along = direction * f.logicalPower();
                assertTrue(along > 0.0);
                if (along < previous - 1e-9) {
                    braking = true;
                }
                if (braking) {
                    assertTrue(along <= previous + 1e-9);
                }
                previous = along;
                assertEquals(f.power1, f.power2, 0);
            }
            assertTrue(braking);
            assertEquals(0, f.turret.getRejectedEncoderSamples());
        }
    }

    @Test public void nectarRejectsAWrapSpikeAndStopsIfItPersists() {
        Fixture f = new Fixture(Turret.NECTAR, Alliance.BLUE);
        double seamAngle = Turret.voltageToAngleDegrees(3.186, Turret.NECTAR);
        f.turret.holdAngle(Turret.wrapDegrees(seamAngle + 30));
        f.voltage = 3.186;
        f.update(null);
        double before = f.turret.getAngleDegrees();

        f.voltage = 1.60;
        f.update(null);
        assertEquals(before, f.turret.getAngleDegrees(), 0);
        assertEquals(1, f.turret.getRejectedEncoderSamples());
        f.update(null);
        assertEquals(0, f.power1, 0);

        f.voltage = 0.004;
        f.update(null);
        assertEquals(Turret.voltageToAngleDegrees(0.004, Turret.NECTAR),
                f.turret.getAngleDegrees(), 1e-9);
        assertTrue(f.logicalPower() > 0);
    }

    @Test public void derivativeSpikeNeverReversesFeedbackAwayFromTarget() {
        for (Turret.Params turretParams : new Turret.Params[]{Turret.NECTAR, Turret.POLLEN}) {
            Fixture f = new Fixture(turretParams, Alliance.BLUE);
            f.turret.holdAngle(25);
            f.update(null);
            assertTrue(f.logicalPower() > 0);

            // Inject a 16-degree ground-bounce / ADC glitch toward target that slips under the
            // spike threshold; damping must brake toward zero rather than driving backward.
            f.turnTo(16);
            f.update(null);
            assertTrue("reversed before target on " + turretParams.homeVoltage, f.logicalPower() >= 0.0);
        }
    }

    @Test public void powerAccelLimitRampsStartupAndReversalsWithoutDelayingBraking() {
        Turret.Params params = new Turret.Params("Slew", 0, 0);
        params.kP = 0.01;
        params.kD = 0.0;
        params.kS = 0.09;
        params.maxPowerAccelPerSec = 6.0;
        Fixture f = new Fixture(params, Alliance.BLUE);

        f.turret.holdAngle(120);
        f.update(null);
        assertEquals(0.21, f.logicalPower(), 1e-9);
        f.update(null);
        assertEquals(0.33, f.logicalPower(), 1e-9);

        // Deceleration drops immediately with no ramp lag.
        f.turnTo(110);
        f.update(null);
        assertEquals(0.19, f.logicalPower(), 1e-9);

        // Reversal from +110 deg toward 0 deg (-110 deg error) cuts the old direction
        // immediately and ramps gently into the new direction.
        f.turret.holdAngle(0);
        f.update(null);
        assertEquals(-0.21, f.logicalPower(), 1e-9);

        // Stop still cuts to zero immediately.
        f.turret.stop();
        assertEquals(0.0, f.logicalPower(), 0);
    }

    @Test public void calibratedTurretsLongStepsSettleInBothDirectionsWithIrregularLoopTiming() {
        for (Turret.Params turretParams : new Turret.Params[]{Turret.NECTAR, Turret.POLLEN}) {
            for (int step : new int[]{-179, -150, -105, -90, 90, 105, 150, 179, 180}) {
                Fixture f = new Fixture(turretParams, Alliance.BLUE);
                double start = -step / 2.0;
                f.turnTo(start);
                double speed = 0;
                double peakSpeed = 0;
                double lowestSincePeak = 0;
                for (int i = 0; i < 180; i++) {
                    double dt = (i % 3 == 0) ? 0.009 : 0.022;
                    f.nanos += Math.round(dt * 1e9);
                    f.turret.holdAngle(start + step);
                    f.turret.update(null);
                    double logical = f.logicalPower();
                    if (i > 3 && Math.abs(f.turret.getErrorDegrees()) > 25) {
                        assertTrue("power dropped during " + step, Math.signum(step) * logical > f.params.kS);
                    }
                    double desired = Math.signum(logical) * Math.max(0, Math.abs(logical) - 0.07) * 800;
                    speed += (desired - speed) * dt / 0.040;
                    // Look for slowing down and speeding back up anywhere during the move.
                    double along = Math.signum(step) * speed;
                    if (!f.turret.isAimed()) {
                        double rebound = Math.min(peakSpeed, along) - lowestSincePeak;
                        assertTrue("speed dip during " + step, rebound <= 0.10 * peakSpeed);
                        if (along > peakSpeed) {
                            peakSpeed = along;
                            lowestSincePeak = along;
                        } else {
                            lowestSincePeak = Math.min(lowestSincePeak, along);
                        }
                    }
                    f.turnTo(f.physicalDegrees + speed * dt);
                }
                assertTrue("did not settle at " + step, f.turret.isAimed());
                assertEquals(0, f.power1, 0);
                assertEquals(0, f.power2, 0);
            }
        }
    }

    @Test public void pollenStopsOnInvalidInputOrStopDuringASweep() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        f.turret.holdAngle(165);
        f.drive(null, 10);
        assertTrue(f.logicalPower() > 0);
        f.voltage = Double.NaN;
        f.update(null);
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
        f.turnTo(10);
        f.drive(null, 4);
        assertTrue(f.logicalPower() > 0);
        f.voltage = 1.6;
        f.update(null);
        f.turret.stop();
        f.update(null);
        assertEquals(0, f.power1, 0);
        assertEquals(0, f.power2, 0);
    }

    @Test public void pollenCorrectionFinishesInsideTheAimingTolerance() {
        Turret.Params params = new Turret.Params("Pollen deadband", 0, 0);
        params.feedbackHysteresisDegrees = Turret.POLLEN.feedbackHysteresisDegrees;
        params.kD = 0;
        Fixture f = new Fixture(params, Alliance.BLUE);

        f.turret.holdAngle(15);
        f.update(null);
        f.turnTo(13.2);
        f.update(null);
        assertTrue(f.power1 > 0);
        f.turnTo(14);
        f.update(null);
        assertEquals(0, f.power1, 0);
        f.turnTo(13.2);
        f.update(null);
        assertEquals(0, f.power1, 0);
    }

    @Test public void pollenNewTargetImmediatelyReversesDirectionWithoutInrushSlam() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        double expectedStart = f.params.kS + f.params.maxPowerAccelPerSec * LOOP_SECONDS;
        f.turret.holdAngle(160);
        f.update(null);
        assertEquals(expectedStart, f.logicalPower(), 1e-9);
        f.turret.holdAngle(-160);
        f.update(null);
        assertEquals(-expectedStart, f.logicalPower(), 1e-9);
        f.turret.stop();
        assertEquals(0.0, f.power1, 0);
        assertEquals(0.0, f.power2, 0);
    }

    @Test public void smallPollenStepUsesTheTunedGainsImmediately() {
        Fixture f = new Fixture(Turret.POLLEN, Alliance.BLUE);
        f.turret.holdAngle(15);
        f.update(null);
        assertEquals(Turret.POLLEN.kP * 15 + Turret.POLLEN.kS, f.logicalPower(), 1e-9);
    }

    @Test public void calibratedTurretsZeroAtMeasuredHomeVoltagesAndDriveForwardServos() {
        Fixture pollen = new Fixture(Turret.POLLEN, Alliance.BLUE);
        pollen.voltage = Turret.POLLEN.homeVoltage;
        pollen.turret.holdAngle(30);
        pollen.update(null);
        assertEquals(0.0, pollen.turret.getAngleDegrees(), 1e-9);
        assertTrue(pollen.logicalPower() > 0);
        assertTrue(pollen.power1 > 0);
        assertEquals(pollen.power1, pollen.power2, 0);

        Fixture nectar = new Fixture(Turret.NECTAR, Alliance.BLUE);
        nectar.voltage = Turret.NECTAR.homeVoltage;
        nectar.turret.holdAngle(30);
        nectar.update(null);
        assertEquals(0.0, nectar.turret.getAngleDegrees(), 1e-9);
        assertEquals(3.189, Turret.NECTAR.encoderMaxVoltage, 1e-9);
        assertTrue(nectar.logicalPower() > 0);
        assertTrue(nectar.power1 > 0);
        assertEquals(nectar.power1, nectar.power2, 0);
        nectar.drive(null, 80);
        assertTrue(nectar.turret.isAimed());
        assertEquals(30.0, nectar.turret.getAngleDegrees(), Turret.NECTAR.toleranceDegrees);
    }

    @Test public void liveOffsetsChangeTrackingWithoutOverwritingCalibration() {
        Fixture nectar = Fixture.nectar(Alliance.BLUE);
        Fixture pollen = Fixture.pollen(Alliance.BLUE);
        Pose robot = pose(87.73, 120, 0);
        nectar.turret.trackHive();
        pollen.turret.trackHive();
        nectar.update(robot);
        pollen.update(robot);
        double pollenAngle = pollen.turret.getTargetAngleDegrees();
        double pollenDistance = pollen.turret.getDistanceToTarget();
        Turret.AimOffsets live = new Turret.AimOffsets();
        live.copyFrom(nectar.params);
        live.leftOffsetInches += 1;
        nectar.turret.update(robot, live);
        assertEquals(38.60, nectar.turret.getDistanceToTarget(), 1e-9);

        live.forwardOffsetInches += 2;
        live.aimTrimDegrees = 5;
        nectar.turret.update(robot, live);
        pollen.update(robot);
        assertEquals(Math.toDegrees(Math.atan2(-38.60, -2)) + 5,
                nectar.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(pollenAngle, pollen.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(pollenDistance, pollen.turret.getDistanceToTarget(), 1e-9);

        nectar.update(robot);
        assertEquals(-90, nectar.turret.getTargetAngleDegrees(), 1e-9);
        assertEquals(37.60, nectar.turret.getDistanceToTarget(), 1e-9);
        nectar.turret.stop();
        nectar.turret.update(robot, live);
        assertEquals(0, nectar.logicalPower(), 0);
        assertTrue(Double.isNaN(nectar.turret.getTargetAngleDegrees()));
    }

    @Test public void invalidLiveOffsetStopsTrackingPowerUntilCorrected() {
        Fixture pollen = Fixture.pollen(Alliance.BLUE);
        Pose robot = pose(89.8739, 132.3744, 0);
        Turret.AimOffsets live = new Turret.AimOffsets();
        live.copyFrom(pollen.params);
        pollen.turret.trackHive();
        pollen.turret.update(robot, live);
        assertTrue(pollen.logicalPower() < 0);
        live.forwardOffsetInches = Double.POSITIVE_INFINITY;
        pollen.turret.update(robot, live);
        assertEquals(0, pollen.logicalPower(), 0);
        live.copyFrom(pollen.params);
        pollen.turret.update(robot, live);
        assertTrue(pollen.logicalPower() < 0);
    }

    @Test public void trimShiftsTheHiveAimCounterClockwise() {
        Fixture f = Fixture.nectar(Alliance.BLUE);
        f.params.aimTrimDegrees = 3;
        f.turret.trackHive();
        f.update(pose(87.73, 120, 0));
        assertEquals(-87, f.turret.getTargetAngleDegrees(), 1e-9);
    }

    @Test public void hivePositionsExposeExpectedCoordinatesAndGuardAgainstInvalidValues() {
        CustomVariable panel = ReflectionConfig.createVariableFromClass(Turret.class);
        assertHiveConfig((CustomVariable) panel.getVariable("RED_BOTTOM"), 58.0, 54.85);
        assertHiveConfig((CustomVariable) panel.getVariable("RED_TOP"), 58.0, 86.65);
        assertHiveConfig((CustomVariable) panel.getVariable("BLUE_BOTTOM"), 83.5, 54.85);
        assertHiveConfig((CustomVariable) panel.getVariable("BLUE_TOP"), 83.5, 86.65);

        Fixture f = Fixture.nectar(Alliance.BLUE);
        Pose robot = pose(87.73, 120, 0);
        f.turret.trackHive(Turret.Cell.FAR);
        f.update(robot);
        assertTrue(f.logicalPower() < 0);

        double originalX = Turret.BLUE_TOP.x;
        try {
            Turret.BLUE_TOP.x = Double.NaN;
            f.update(robot);
            assertEquals(0, f.logicalPower(), 0);
            assertEquals(originalX, f.turret.getTargetX(), 0);
        } finally {
            Turret.BLUE_TOP.x = originalX;
        }
        f.update(robot);
        assertTrue(f.logicalPower() < 0);
    }

    private static void assertHiveConfig(CustomVariable group, double x, double y) {
        assertEquals(x, (Double) group.getVariable("x").getValue(), 1e-9);
        assertEquals(y, (Double) group.getVariable("y").getValue(), 1e-9);
    }

    @Test public void anglesWrapToTheHalfOpenTurn() {
        assertEquals(0, Turret.wrapDegrees(0), 0);
        assertEquals(180, Turret.wrapDegrees(180), 0);
        assertEquals(180, Turret.wrapDegrees(-180), 0);
        assertEquals(-170, Turret.wrapDegrees(190), 1e-9);
        assertEquals(170, Turret.wrapDegrees(-190), 1e-9);
        assertEquals(180, Turret.wrapDegrees(540), 0);
        assertEquals(10, Turret.wrapDegrees(-710), 1e-9);
    }
}
