package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

public class AutoSequencesTest {

    @Before
    public void setUp() {
        Scheduler.reset();
    }

    @After
    public void tearDown() {
        Scheduler.reset();
    }

    private static void runToCompletion(Command command, long timeoutMs) {
        Scheduler.schedule(command);
        long deadline = System.nanoTime() + timeoutMs * 1_000_000L;
        while (Scheduler.isScheduled(command) || Scheduler.isRunning(command)) {
            Scheduler.execute();
            assertTrue("Command timed out after " + timeoutMs + " ms",
                    System.nanoTime() < deadline);
            Thread.yield();
        }
    }

    private static void assertValidPath(String label, Path path) {
        for (int i = 0; i <= 20; i++) {
            double t = i / 20.0;
            Pose pose = path.get(t);
            assertTrue(label + " x finite at t=" + t, Double.isFinite(pose.x()));
            assertTrue(label + " y finite at t=" + t, Double.isFinite(pose.y()));
            assertTrue(label + " heading finite at t=" + t, Double.isFinite(pose.heading()));
        }
    }

    private static void assertContinuousChain(String autoName, Pose start, Path... paths) {
        Pose expected = start;
        for (int i = 0; i < paths.length; i++) {
            Path path = paths[i];
            assertValidPath(autoName + "[" + i + "]", path);
            Pose actualStart = path.get(0.0);
            assertEquals(autoName + "[" + i + "] start x", expected.x(), actualStart.x(), 1e-3);
            assertEquals(autoName + "[" + i + "] start y", expected.y(), actualStart.y(), 1e-3);
            expected = path.get(1.0);
        }
    }

    @Test
    public void shootLowersFlowerMechDuringFeedWhenFlowerNext() {
        List<String> events = new ArrayList<>();
        List<String> stages = new ArrayList<>();
        AtomicBoolean atSpeed = new AtomicBoolean(false);

        Command cmd = AutoSequences.shoot(
                "Corner",
                40,
                500,
                true,
                0,
                stages::add,
                () -> events.add("startFlywheels"),
                atSpeed::get,
                () -> events.add("startFeed"),
                () -> events.add("stopShooting"),
                () -> events.add("rampDown")
        );

        Scheduler.schedule(cmd);
        // Tick while flywheel is still spinning up: neither feed nor rampDown should run yet.
        for (int i = 0; i < 5; i++) {
            Scheduler.execute();
        }
        assertEquals(Arrays.asList("startFlywheels"), events);
        assertEquals(Arrays.asList("Corner - spin up"), stages);

        // Once flywheel hits speed, feed starts, ramp lowers during feed, then stopShooting runs.
        atSpeed.set(true);
        long deadline = System.nanoTime() + 2_000_000_000L;
        while (Scheduler.isScheduled(cmd) || Scheduler.isRunning(cmd)) {
            Scheduler.execute();
            assertTrue("Shoot command timed out", System.nanoTime() < deadline);
            Thread.yield();
        }

        assertEquals(
                Arrays.asList("startFlywheels", "startFeed", "rampDown", "stopShooting"),
                events
        );
        assertEquals(Arrays.asList("Corner - spin up", "Corner - feed"), stages);
    }

    @Test
    public void shootDoesNotLowerFlowerMechWhenNotFlowerNext() {
        List<String> events = new ArrayList<>();

        Command cmd = AutoSequences.shoot(
                "Preload",
                25,
                500,
                false,
                0,
                s -> { },
                () -> events.add("startFlywheels"),
                () -> true,
                () -> events.add("startFeed"),
                () -> events.add("stopShooting"),
                () -> events.add("rampDown")
        );

        runToCompletion(cmd, 2000);

        assertEquals(Arrays.asList("startFlywheels", "startFeed", "stopShooting"), events);
        assertFalse(events.contains("rampDown"));
    }

    @Test
    public void shootWithDelayLowersRampMidFeedAndClampsOversizedDelay() {
        List<String> events = new ArrayList<>();
        long[] feedStartNanos = {0};
        long[] rampDownNanos = {0};
        long[] stopNanos = {0};

        Command delayed = AutoSequences.shoot(
                "Delayed",
                60,
                500,
                true,
                25,
                s -> { },
                () -> events.add("startFlywheels"),
                () -> true,
                () -> {
                    feedStartNanos[0] = System.nanoTime();
                    events.add("startFeed");
                },
                () -> {
                    stopNanos[0] = System.nanoTime();
                    events.add("stopShooting");
                },
                () -> {
                    rampDownNanos[0] = System.nanoTime();
                    events.add("rampDown");
                }
        );

        runToCompletion(delayed, 2000);
        assertEquals(
                Arrays.asList("startFlywheels", "startFeed", "rampDown", "stopShooting"),
                events
        );
        assertTrue("rampDown should occur at least 20 ms after feed starts",
                (rampDownNanos[0] - feedStartNanos[0]) >= 20_000_000L);
        assertTrue("stopShooting should occur after rampDown",
                stopNanos[0] >= rampDownNanos[0]);

        // Oversized delay (5000 ms > 30 ms feed) must clamp to feedMs so it does not stall.
        List<String> clampedEvents = new ArrayList<>();
        long startNanos = System.nanoTime();
        Command clamped = AutoSequences.shoot(
                "Clamped",
                30,
                500,
                true,
                5000,
                s -> { },
                () -> clampedEvents.add("startFlywheels"),
                () -> true,
                () -> clampedEvents.add("startFeed"),
                () -> clampedEvents.add("stopShooting"),
                () -> clampedEvents.add("rampDown")
        );
        runToCompletion(clamped, 2000);
        long elapsedMs = (System.nanoTime() - startNanos) / 1_000_000L;
        assertEquals(
                Arrays.asList("startFlywheels", "startFeed", "rampDown", "stopShooting"),
                clampedEvents
        );
        assertTrue("Clamped delay should not extend shoot near 5000 ms (elapsed=" + elapsedMs + ")",
                elapsedMs < 500);
    }

    @Test
    public void consecutiveFlowersRaiseRampOnReturnThenLowerAgainWhileShooting() {
        List<String> events = new ArrayList<>();
        AtomicBoolean followDone = new AtomicBoolean(false);
        long[] followStartNanos = {0};

        Command fakeReturnFollow = Command.build()
                .setStart(() -> {
                    followStartNanos[0] = System.nanoTime();
                    events.add("followReturnStart");
                })
                .setExecute(() -> {
                    if (System.nanoTime() - followStartNanos[0] >= 40_000_000L) {
                        followDone.set(true);
                    }
                })
                .setDone(followDone::get)
                .setEnd(c -> events.add("followReturnEnd"));

        Command sequence = sequential(
                AutoSequences.returnToShootingSpot(fakeReturnFollow, 15, () -> events.add("rampUp")),
                AutoSequences.shoot(
                        "Flower 1",
                        30,
                        500,
                        true,
                        0,
                        s -> { },
                        () -> events.add("startFlywheels"),
                        () -> true,
                        () -> events.add("startFeed"),
                        () -> events.add("stopShooting"),
                        () -> events.add("rampDown")
                )
        );

        runToCompletion(sequence, 2000);

        assertEquals(
                Arrays.asList(
                        "followReturnStart",
                        "rampUp",
                        "followReturnEnd",
                        "startFlywheels",
                        "startFeed",
                        "rampDown",
                        "stopShooting"
                ),
                events
        );
    }

    @Test
    public void rampUpWindowRaisesAtStartTAndLowersAtEndTWithoutChatter() {
        List<String> events = new ArrayList<>();
        double[] t = {0.0};
        AtomicBoolean busy = new AtomicBoolean(false);

        Command fakeFollow = Command.build()
                .setStart(() -> {
                    t[0] = 0.0;
                    busy.set(true);
                })
                .setDone(() -> !busy.get());

        Command cmd = AutoSequences.withRampUpWindow(
                fakeFollow,
                () -> t[0],
                busy::get,
                0.1,
                0.85,
                () -> events.add("rampUp"),
                () -> events.add("rampDown")
        );

        Scheduler.schedule(cmd);
        // Before t = 0.1: stays down.
        t[0] = 0.0;
        Scheduler.execute();
        t[0] = 0.09;
        Scheduler.execute();
        assertTrue(events.isEmpty());

        // At t = 0.1: raises once and stays up even if t jitters or advances inside [0.1, 0.85).
        t[0] = 0.1;
        Scheduler.execute();
        t[0] = 0.08;
        Scheduler.execute();
        t[0] = 0.5;
        Scheduler.execute();
        t[0] = 0.84;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp"), events);

        // At t = 0.85: lowers once and stays down until path finishes.
        t[0] = 0.85;
        Scheduler.execute();
        t[0] = 0.83;
        Scheduler.execute();
        t[0] = 1.0;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp", "rampDown"), events);
        assertTrue(Scheduler.isRunning(cmd));

        busy.set(false);
        for (int i = 0; i < 5 && (Scheduler.isScheduled(cmd) || Scheduler.isRunning(cmd)); i++) {
            Scheduler.execute();
        }
        assertFalse(Scheduler.isRunning(cmd));
        assertEquals(Arrays.asList("rampUp", "rampDown"), events);
    }

    @Test
    public void rampUpWindowLowersOnEarlyFinishAndSkipsRaiseWhenPastLowerT() {
        // Early finish inside [0.1, 0.85) must lower the ramp and finish cleanly.
        List<String> earlyEvents = new ArrayList<>();
        double[] t = {0.0};
        AtomicBoolean busy = new AtomicBoolean(false);
        Command earlyFollow = Command.build()
                .setStart(() -> {
                    t[0] = 0.0;
                    busy.set(true);
                })
                .setDone(() -> !busy.get());

        Command earlyCmd = AutoSequences.withRampUpWindow(
                earlyFollow,
                () -> t[0],
                busy::get,
                0.1,
                0.85,
                () -> earlyEvents.add("rampUp"),
                () -> earlyEvents.add("rampDown")
        );

        Scheduler.schedule(earlyCmd);
        Scheduler.execute();
        t[0] = 0.2;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp"), earlyEvents);

        busy.set(false);
        for (int i = 0; i < 5 && (Scheduler.isScheduled(earlyCmd) || Scheduler.isRunning(earlyCmd)); i++) {
            Scheduler.execute();
        }
        assertFalse(Scheduler.isRunning(earlyCmd));
        assertEquals(Arrays.asList("rampUp", "rampDown"), earlyEvents);

        // Jumping past 0.85 before raising must not spuriously raise the ramp.
        List<String> jumpEvents = new ArrayList<>();
        Command jumpFollow = Command.build()
                .setStart(() -> {
                    t[0] = 0.0;
                    busy.set(true);
                })
                .setDone(() -> !busy.get());

        Command jumpCmd = AutoSequences.withRampUpWindow(
                jumpFollow,
                () -> t[0],
                busy::get,
                0.1,
                0.85,
                () -> jumpEvents.add("rampUp"),
                () -> jumpEvents.add("rampDown")
        );

        Scheduler.schedule(jumpCmd);
        Scheduler.execute();
        t[0] = 0.9;
        Scheduler.execute();
        busy.set(false);
        for (int i = 0; i < 5 && (Scheduler.isScheduled(jumpCmd) || Scheduler.isRunning(jumpCmd)); i++) {
            Scheduler.execute();
        }
        assertFalse(Scheduler.isRunning(jumpCmd));
        assertEquals(Arrays.asList("rampDown"), jumpEvents);
    }

    @Test
    public void rampUpWindowUsesLiveThresholdSuppliers() {
        List<String> events = new ArrayList<>();
        double[] t = {0.0};
        double[] lowerT = {0.85};
        AtomicBoolean busy = new AtomicBoolean(false);
        Command fakeFollow = Command.build()
                .setStart(() -> {
                    t[0] = 0.0;
                    busy.set(true);
                })
                .setDone(() -> !busy.get());

        Command cmd = AutoSequences.withRampUpWindow(
                fakeFollow,
                () -> t[0],
                busy::get,
                () -> 0.1,
                () -> lowerT[0],
                () -> events.add("rampUp"),
                () -> events.add("rampDown")
        );

        // Update threshold after command construction (e.g. via FTC Dashboard @Config).
        lowerT[0] = 0.4;

        Scheduler.schedule(cmd);
        t[0] = 0.1;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp"), events);

        t[0] = 0.39;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp"), events);

        t[0] = 0.4;
        Scheduler.execute();
        assertEquals(Arrays.asList("rampUp", "rampDown"), events);

        busy.set(false);
        for (int i = 0; i < 5 && (Scheduler.isScheduled(cmd) || Scheduler.isRunning(cmd)); i++) {
            Scheduler.execute();
        }
        assertFalse(Scheduler.isRunning(cmd));
    }

    @Test
    public void cam2TipConfirmedStartHeadingAndPathsAreValidAndContinuous() {
        Cam_2tip_confimed auto = new Cam_2tip_confimed();
        assertEquals(0.0, auto.startPose().heading(), 1e-9);
        assertContinuousChain(
                "Cam_2tip_confimed",
                auto.startPose(),
                auto.intakeCorner(),
                auto.shootCorner(),
                auto.intakeFlower(),
                auto.shootFlower(),
                auto.intakeflower2(),
                auto.intakeFlower2(),
                auto.path7()
        );
    }

    private static double wrappedAngleError(double a, double b) {
        return Math.atan2(Math.sin(a - b), Math.cos(a - b));
    }

    @Test
    public void cam2TipConfirmedParkStartHeadingAndPathsAreValidAndContinuous() {
        Cam_2tip_confirmedPark auto = new Cam_2tip_confirmedPark();
        assertEquals(0.0, auto.startPose().heading(), 1e-9);
        Path intakeFlower2 = auto.intakeFlower2();
        Path path7 = auto.path7();
        Path path8 = auto.path8();
        assertContinuousChain(
                "Cam_2tip_confirmedPark",
                auto.startPose(),
                auto.intakeCorner(),
                auto.shootCorner(),
                auto.intakeFlower(),
                auto.shootFlower(),
                auto.intakeflower2(),
                intakeFlower2,
                path7,
                path8
        );
        assertEquals(0.0, wrappedAngleError(intakeFlower2.get(1.0).heading(), path7.get(0.0).heading()), 1e-6);
        assertEquals(0.0, wrappedAngleError(path7.get(1.0).heading(), path8.get(0.0).heading()), 1e-6);
        Pose finalPose = path8.get(1.0);
        assertEquals(133.7912, finalPose.x(), 1e-3);
        assertEquals(49.5931, finalPose.y(), 1e-3);
        assertEquals(0.0, wrappedAngleError(finalPose.heading(), Math.toRadians(270.0)), 1e-6);
    }

    @Test
    public void cam2TipFlower2RampRaiseTMatchesFivePercentPathCompletion() {
        Cam_2tip_confimed blueConfirmed = new Cam_2tip_confimed();
        RedCamTwoTipConfirmed redConfirmed = new RedCamTwoTipConfirmed();
        Cam_2tip_confirmedPark bluePark = new Cam_2tip_confirmedPark();

        assertTrue(Cam_2tip_confimed.flower2TravelRampRaiseT < Cam_2tip_confimed.flower2TravelRampLowerT);
        assertTrue(Cam_2tip_confirmedPark.flower2TravelRampRaiseT < Cam_2tip_confirmedPark.flower2TravelRampLowerT);

        assertEquals(
                0.05,
                blueConfirmed.intakeflower2().curve.pathCompletion(Cam_2tip_confimed.flower2TravelRampRaiseT),
                0.005
        );
        assertEquals(
                0.05,
                redConfirmed.intakeflower2().curve.pathCompletion(Cam_2tip_confimed.flower2TravelRampRaiseT),
                0.005
        );
        assertEquals(
                0.05,
                bluePark.intakeflower2().curve.pathCompletion(Cam_2tip_confirmedPark.flower2TravelRampRaiseT),
                0.005
        );
    }

    @Test
    public void cam3TipPartnerParkStartHeadingAndPathsAreValidAndContinuous() {
        Cam_3Tip_If_partner_has_park auto = new Cam_3Tip_If_partner_has_park();
        assertEquals(0.0, auto.startPose().heading(), 1e-9);
        assertContinuousChain(
                "Cam_3Tip_If_partner_has_park",
                auto.startPose(),
                auto.intakeCorner(),
                auto.shootCorner(),
                auto.intakeFlower(),
                auto.shootFlower(),
                auto.intakeRobot(),
                auto.shootRobot(),
                auto.intakeFlower2(),
                auto.shootFlower2(),
                auto.park()
        );
    }

    @Test
    public void cam3TipRobotPreloadFirstStartHeadingAndPathsAreValidAndContinuous() {
        Cam_3_Tip_Robot_Preload_First auto = new Cam_3_Tip_Robot_Preload_First();
        assertEquals(0.0, auto.startPose().heading(), 1e-9);
        assertContinuousChain(
                "Cam_3_Tip_Robot_Preload_First",
                auto.startPose(),
                auto.intakeRobot(),
                auto.intakeoffRobot(),
                auto.shootOffRobot(),
                auto.intakeFlower(),
                auto.shootFlower1(),
                auto.intakeFlower2(),
                auto.shootFlower2(),
                auto.intakeGarden(),
                auto.shootGarden(),
                auto.park()
        );
    }

    @Test
    public void existingShootingAutosPathsAreValid() {
        Blue2TipConfirmed blueConfirmed = new Blue2TipConfirmed();
        for (Path p : new Path[]{
                blueConfirmed.intakeCorner(),
                blueConfirmed.travelThroughHive(),
                blueConfirmed.runToFlower(),
                blueConfirmed.returnFromFlower(),
                blueConfirmed.intakeFlower2(),
                blueConfirmed.returnFromFlower2(),
                blueConfirmed.park()
        }) {
            assertValidPath("Blue2TipConfirmed", p);
        }

        BlueTwoTip blueTwoTip = new BlueTwoTip();
        for (Path p : new Path[]{
                blueTwoTip.intakeCorner(),
                blueTwoTip.travelThroughHive(),
                blueTwoTip.runToFlower(),
                blueTwoTip.returnFromFlower(),
                blueTwoTip.park()
        }) {
            assertValidPath("BlueTwoTip", p);
        }

        RedTwoTip redTwoTip = new RedTwoTip();
        for (Path p : new Path[]{
                redTwoTip.intakeCorner(),
                redTwoTip.travelThroughHive(),
                redTwoTip.runToFlower(),
                redTwoTip.returnFromFlower(),
                redTwoTip.park()
        }) {
            assertValidPath("RedTwoTip", p);
        }

        Itkan itkan = new Itkan();
        for (Path p : new Path[]{
                itkan.intakeCorner(),
                itkan.shootCorner(),
                itkan.intakeFlower(),
                itkan.shootFlower(),
                itkan.intakeRobot(),
                itkan.shootRobot(),
                itkan.intakeFlower2(),
                itkan.shootFlower2(),
                itkan.park()
        }) {
            assertValidPath("Itkan", p);
        }
    }
}
