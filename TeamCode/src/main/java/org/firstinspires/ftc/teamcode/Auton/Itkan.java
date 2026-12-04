package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;
import org.firstinspires.ftc.teamcode.Subsystems.FlywheelPollen;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.PushbackRamp;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Config
@Autonomous(name = "Itkan", group = "Blueton", preselectTeleOp = "TeleOp")
public class Itkan extends LinearOpMode {
    public static double pollenRPM = 2700;
    public static double nectarRPM = -6000;
    public static double pickupMs = 500;
    public static double flowerPickupMs = 1000;
    public static double rampRaiseDelayMs = 500;
    public static double shootRampLowerDelayMs = 0;
    public static double spinupTimeoutMs = 2000;
    public static double feedMs = 700;

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private PushbackRamp ramp;
    private FlywheelPollen pollenWheel;
    private FlywheelNectar nectarWheel;
    private String stage = "Ready";

    private final AutoCache.Alliance alliance;

    private final Pose start;
    private final Pose intakeCorner;
    private final Pose shootCorner;
    private final Pose shootCornerSegment1Heading;
    private final Pose shootCornerSegment3Start;
    private final Pose shootCornerSegment3End;
    private final Pose intakeFlowerStart;
    private final Pose intakeFlower;
    private final Pose intakeFlowerControl1;
    private final Pose shootFlowerStart;
    private final Pose shootFlower;
    private final Pose shootFlowerControl1;
    private final Pose intakeRobot;
    private final Pose intakeRobotControl1;
    private final Pose intakeRobotSegment1Start;
    private final Pose intakeRobotSegment1End;
    private final Pose intakeRobotSegment2Heading;
    private final Pose shootRobot;
    private final Pose shootRobotSegment1Heading;
    private final Pose shootRobotSegment3Start;
    private final Pose shootRobotSegment3End;
    private final Pose intakeFlower2;
    private final Pose intakeFlower2Control1;
    private final Pose intakeFlower2Segment1Start;
    private final Pose intakeFlower2Segment1End;
    private final Pose shootFlower2Start;
    private final Pose shootFlower2;
    private final Pose park;
    private final Pose parkControl1;
    private final Pose parkSegment1Start;
    private final Pose parkSegment1End;
    private final Pose parkSegment2Heading;
    private final Pose point10;

    public Itkan() {
        this(PoseFactory.degrees(), AutoCache.Alliance.BLUE);
    }

    protected Itkan(PoseFactory poseFactory, AutoCache.Alliance alliance) {
        this.alliance = alliance;
        start = poseFactory.of(90.6068, 133.3487, 0);
        intakeCorner = poseFactory.of(129.7611, 133.5026, 0);
        shootCorner = poseFactory.of(103.9551, 20.5566, 220);
        shootCornerSegment1Heading = poseFactory.of(103.9551, 20.5566, 0);
        shootCornerSegment3Start = poseFactory.of(103.9551, 20.5566, 77.1299);
        shootCornerSegment3End = poseFactory.of(103.9551, 20.5566, 220);
        intakeFlowerStart = poseFactory.of(103.9551, 20.5566, 220);
        intakeFlower = poseFactory.of(95.3641, 14.84, 270);
        intakeFlowerControl1 = poseFactory.of(84.0847, 46.7463, 0);
        shootFlowerStart = poseFactory.of(95.3641, 14.84, 270);
        shootFlower = poseFactory.of(103.7369, 19.6769, 220);
        shootFlowerControl1 = poseFactory.of(84.1773, 46.468, 0);
        intakeRobot = poseFactory.of(133.4305, 70.5568, -90);
        intakeRobotControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(12, 60, 0)
                : poseFactory.of(121.1413, 109.1145, 0);
        intakeRobotSegment1Start = alliance == AutoCache.Alliance.RED
                ? shootFlower : poseFactory.of(133.4305, 70.5568, 229);
        intakeRobotSegment1End = poseFactory.of(133.4305, 70.5568, 270);
        intakeRobotSegment2Heading = poseFactory.of(133.4305, 70.5568, 270);
        shootRobot = poseFactory.of(96.3359, 118.5073, -13);
        shootRobotSegment1Heading = poseFactory.of(96.3359, 118.5073, 270);
        shootRobotSegment3Start = poseFactory.of(96.3359, 118.5073, -52.2744);
        shootRobotSegment3End = poseFactory.of(96.3359, 118.5073, 347);
        intakeFlower2 = poseFactory.of(122.9274, 94.2608, 360);
        intakeFlower2Control1 = poseFactory.of(121.9746, 94.7202, 0);
        intakeFlower2Segment1Start = poseFactory.of(122.9274, 94.2608, 347);
        intakeFlower2Segment1End = poseFactory.of(122.9274, 94.2608, 0);
        shootFlower2Start = poseFactory.of(122.9274, 94.2608, 0);
        shootFlower2 = poseFactory.of(96.4505, 118.1797, 347);
        park = poseFactory.of(132.8863, 37.7609, -90);
        parkControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(9, 40, 0)
                : poseFactory.of(132.2831, 86.7698, 0);
        parkSegment1Start = poseFactory.of(132.8863, 37.7609, 347);
        parkSegment1End = poseFactory.of(132.8863, 37.7609, 270);
        parkSegment2Heading = poseFactory.of(132.8863, 37.7609, 270);
        point10 = poseFactory.of(112.8889, 103.7576, 106.8571);
    }

    public Command autoRoutine() {
        return sequential(
                instant(() -> follower.hold(start)),
                feedWhenReady("Preload", false),
                collectAndScore("Corner", intakeCorner(), shootCorner(), false, true),
                collectAndScore(alliance == AutoCache.Alliance.RED ? "Scoring flower" : "Audience flower", intakeFlower(), shootFlower(), true, false),
                collectAndScore("Robot pickup", intakeRobot(), shootRobot(), false, true),
                collectAndScore("Alliance flower", intakeFlower2(), shootFlower2(), true, false),
                instant(() -> {
                    stage = "Park";
                    stopMechanisms();
                }),
                followToEnd(park()),
                instant(() -> stage = "Complete")
        );
    }

    private Command followToEnd(Path path) {
        return AutoSequences.followToEnd(follower, path);
    }

    private Command collectAndScore(
            String location,
            Path pickup,
            Path scoring,
            boolean flower,
            boolean flowerNext
    ) {
        Command returnDrive = flower
                ? AutoSequences.returnToShootingSpot(followToEnd(scoring), rampRaiseDelayMs, ramp::up)
                : followToEnd(scoring);
        return sequential(
                instant(() -> {
                    stage = location + " - collect";
                    transfer.pollenBlock();
                    intake.intake();
                    if (flower) {
                        ramp.down();
                    }
                }),
                followToEnd(pickup),
                waitMs(flower ? flowerPickupMs : pickupMs),
                instant(() -> {
                    stage = location + " - return to score";
                    transfer.pollenBlock();
                    startFlywheels();
                }),
                returnDrive,
                feedWhenReady(location, flowerNext)
        );
    }

    private void startFlywheels() {
        pollenWheel.runAtRPM(pollenRPM);
        nectarWheel.runAtRPM(nectarRPM);
    }

    private Command feedWhenReady(String location, boolean lowerFlowerMech) {
        return AutoSequences.shoot(
                location,
                feedMs,
                spinupTimeoutMs,
                lowerFlowerMech,
                shootRampLowerDelayMs,
                s -> stage = s,
                this::startFlywheels,
                pollenWheel::isAtSpeed,
                () -> {
                    transfer.pollenRelease();
                    transfer.on();
                    intake.intake();
                },
                this::stopShooting,
                ramp::down
        );
    }

    private void stopShooting() {
        if (transfer != null) {
            transfer.off();
            transfer.pollenBlock();
        }
    }

    @Override
    public void runOpMode() {
        AutoCache.clear();
        Scheduler.reset();
        boolean started = false;
        try {
            intake = new Intake(hardwareMap);
            transfer = new Transfer(hardwareMap);
            ramp = new PushbackRamp(hardwareMap);
            pollenWheel = new FlywheelPollen(hardwareMap);
            nectarWheel = new FlywheelNectar(hardwareMap);
            stopMechanisms();
            follower = Constants.create(hardwareMap);
            follower.setPose(start);
            follower.update();
            Command routine = autoRoutine();
            telemetry.addData("Stage", stage);
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }
            started = true;
            schedule(routine);
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                pollenWheel.update();
                nectarWheel.update();

                telemetry.addData("Stage", stage);
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("Pollen RPM", pollenWheel.getRPM());
                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }
                telemetry.update();
                idle();
            }
        } finally {
            Scheduler.reset();
            stopMechanisms();
            if (follower != null) {
                follower.stop();
                follower.update();
                if (started) {
                    AutoCache.save(follower.pose(), alliance);
                }
            }
        }
    }

    private void stopMechanisms() {
        if (intake != null) {
            intake.stop();
        }
        if (transfer != null) {
            transfer.off();
            transfer.closeGates();
        }
        if (ramp != null) {
            ramp.up();
        }
        if (pollenWheel != null) {
            pollenWheel.stop();
        }
        if (nectarWheel != null) {
            nectarWheel.stop();
        }
    }

    public Path intakeCorner() {
        return Paths.line(start, intakeCorner).constant(intakeCorner);
    }

    public Path shootCorner() {
        if (alliance == AutoCache.Alliance.RED) {
            Pose downfield = intakeCorner.withHeading(Math.toRadians(270));
            return Paths.curve(intakeCorner, new Pose(12, 70, 0), shootCorner)
                    .heading(Interpolator.piecewise()
                            .until(0.0944, Interpolator.constant(intakeCorner))
                            .until(0.55, Interpolator.linear(intakeCorner, downfield))
                            .until(1, Interpolator.linear(downfield, shootCorner)));
        }
        return Paths.line(intakeCorner, shootCorner).heading(Interpolator.piecewise().until(0.0944, Interpolator.constant(shootCornerSegment1Heading)).until(0.5472, Interpolator.tangent.reverse()).until(1, Interpolator.linear(shootCornerSegment3Start, shootCornerSegment3End)));
    }

    public Path intakeFlower() {
        return Paths.curve(intakeFlowerStart, intakeFlowerControl1, intakeFlower).linear(intakeFlowerStart, intakeFlower);
    }

    public Path shootFlower() {
        return Paths.curve(shootFlowerStart, shootFlowerControl1, shootFlower).linear(shootFlowerStart, shootFlower);
    }

    public Path intakeRobot() {
        return Paths.curve(shootFlower, intakeRobotControl1, intakeRobot).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(intakeRobotSegment1Start, intakeRobotSegment1End)).until(1, Interpolator.constant(intakeRobotSegment2Heading)));
    }

    public Path shootRobot() {
        if (alliance == AutoCache.Alliance.RED) {
            // Stay outside the support legs until the robot is south of the hive.
            return Paths.curve(intakeRobot, new Pose(17, 44, 0), shootRobot)
                    .heading(Interpolator.piecewise()
                            .until(0.1168, Interpolator.constant(intakeRobot))
                            .until(1, Interpolator.linear(intakeRobot, shootRobot)));
        }
        return Paths.line(intakeRobot, shootRobot).heading(Interpolator.piecewise().until(0.1168, Interpolator.constant(shootRobotSegment1Heading)).until(0.75, Interpolator.tangent.reverse()).until(1, Interpolator.linear(shootRobotSegment3Start, shootRobotSegment3End)));
    }

    public Path intakeFlower2() {
        return Paths.curve(shootRobot, intakeFlower2Control1, intakeFlower2).heading(Interpolator.piecewise().until(1, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End)));
    }

    public Path shootFlower2() {
        return Paths.line(shootFlower2Start, shootFlower2).linear(shootFlower2Start, shootFlower2);
    }

    public Path park() {
        return Paths.curve(shootFlower2, parkControl1, park).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(parkSegment1Start, parkSegment1End)).until(1, Interpolator.constant(parkSegment2Heading)));
    }

    public Path path10() {
        return Paths.line(park, point10).tangent();
    }
}
