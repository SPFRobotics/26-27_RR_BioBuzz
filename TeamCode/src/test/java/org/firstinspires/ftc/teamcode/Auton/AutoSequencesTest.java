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
