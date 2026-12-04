package org.firstinspires.ftc.teamcode.Utilities;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class AutoCacheTest {
    @Before
    public void setUp() {
        AutoCache.clear();
    }

    @After
    public void tearDown() {
        AutoCache.clear();
    }

    @Test
    public void peekSnapshotPreservesPoseAndAllianceAcrossRepeatedTeleOpInits() {
        Pose parkPose = new Pose(127.2438, 21.2716, Math.PI);
        AutoCache.save(parkPose, Alliance.BLUE);

        AutoCache.Snapshot first = AutoCache.peekSnapshot();
        assertEquals(parkPose, first.pose);
        assertEquals(Alliance.BLUE, first.alliance);

        // Re-initializing or restarting TeleOp still sees the cached pose and alliance.
        AutoCache.Snapshot second = AutoCache.peekSnapshot();
        assertEquals(parkPose, second.pose);
        assertEquals(Alliance.BLUE, second.alliance);

        // Starting a new Auto clears the previous handoff cleanly.
        AutoCache.clear();
        AutoCache.Snapshot cleared = AutoCache.peekSnapshot();
        assertNull(cleared.pose);
        assertEquals(Alliance.UNKNOWN, cleared.alliance);
    }

    @Test
    public void consumeSnapshotStillClearsForLegacyCallers() {
        Pose pose = new Pose(54.1261, 10.2256, Math.PI);
        AutoCache.save(pose, Alliance.RED);

        AutoCache.Snapshot consumed = AutoCache.consumeSnapshot();
        assertEquals(pose, consumed.pose);
        assertEquals(Alliance.RED, consumed.alliance);

        AutoCache.Snapshot empty = AutoCache.peekSnapshot();
        assertNull(empty.pose);
        assertEquals(Alliance.UNKNOWN, empty.alliance);
    }
}
