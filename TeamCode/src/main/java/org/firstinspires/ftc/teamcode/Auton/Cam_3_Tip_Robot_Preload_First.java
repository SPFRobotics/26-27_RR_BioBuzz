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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;
import org.firstinspires.ftc.teamcode.Subsystems.FlywheelPollen;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.PushbackRamp;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache;
import org.firstinspires.ftc.teamcode.Utilities.LedLights;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(name = "B- 3Tip Robot Preload First", group = "Blueton", preselectTeleOp = "TeleOp")
public class Cam_3_Tip_Robot_Preload_First extends LinearOpMode {
    private static final double LED_CYCLE_SECONDS = 10.0;

    public static double pollenRPM = 2700;
    public static double nectarRPM = -6000;
    public static double flywheelSpinupTimeoutMs = 2000;
    public static double preloadShootMs = 900;
    public static double robotIntakeMs = 250;
    public static double offRobotShootMs = 900;
    public static double flower1ShootMs = 900;
    public static double flower2ShootMs = 900;
    public static double gardenIntakeMs = 250;
    public static double gardenShootMs = 900;
    public static double flowerIntakeMs = 2000;
    // Distance to either side of the flower intake pose, in robot-relative inches.
    public static double flowerStrafeInches = 1.5;
    public static double flowerStrafePower = 0.25;
    public static double returnRampRaiseDelayMs = 500;
    public static double shootRampLowerDelayMs = 0;

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private PushbackRamp pushbackRamp;
    private FlywheelPollen pollenWheel;
    private FlywheelNectar nectarWheel;
    private LedLights leds;
    private String stage = "Ready";

    private final AutoCache.Alliance alliance;

    private final Pose start;
    private final Pose intakeRobot;
    private final Pose intakeRobotControl1;
    private final Pose intakeoffRobot;
    private final Pose shootOffRobot;
    private final Pose shootOffRobotControl1;
    private final Pose shootOffRobotControl2;
    private final Pose shootOffRobotSegment1Heading;
    private final Pose shootOffRobotSegment2Start;
    private final Pose shootOffRobotSegment2End;
    private final Pose intakeFlowerStart;
    private final Pose intakeFlower;
    private final Pose shootFlower1Start;
    private final Pose shootFlower1;
    private final Pose intakeFlower2;
    private final Pose intakeFlower2Control1;
    private final Pose intakeFlower2Segment1Start;
    private final Pose intakeFlower2Segment1End;
    private final Pose intakeFlower2Segment2Heading;
    private final Pose intakeFlower2Segment3Start;
    private final Pose intakeFlower2Segment3End;
    private final Pose intakeFlower2Segment4Heading;
    private final Pose shootFlower2;
    private final Pose shootFlower2Control1;
    private final Pose intakeGarden;
    private final Pose shootGarden;
    private final Pose park;
    private final Pose parkControl1;
    private final Pose parkSegment1Heading;
    private final Pose parkSegment2Start;
    private final Pose parkSegment2End;

    public Cam_3_Tip_Robot_Preload_First() {
        this(PoseFactory.degrees(), AutoCache.Alliance.BLUE);
    }

    protected Cam_3_Tip_Robot_Preload_First(PoseFactory poseFactory, AutoCache.Alliance alliance) {
        this.alliance = alliance;
        start = poseFactory.of(89.8739, 132.3744, 0);
        intakeRobot = poseFactory.of(133.1507, 77.2394, 270);
        // Swing away from the Red hive legs before reaching the partner's pickup lane.
        intakeRobotControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(16, 58.8241, 0)
                : poseFactory.of(111.9316, 85.1759, 0);
        intakeoffRobot = poseFactory.of(133.0409, 69.6808, 270);
        shootOffRobot = poseFactory.of(108.39, 17.0835, 222);
        shootOffRobotControl1 = poseFactory.of(113.582, 111.0106, 0);
        shootOffRobotControl2 = alliance == AutoCache.Alliance.RED
                ? new Pose(25, 74.4863, 0)
                : poseFactory.of(110.3046, 69.5137, 0);
        shootOffRobotSegment1Heading = poseFactory.of(108.39, 17.0835, 270);
        shootOffRobotSegment2Start = poseFactory.of(108.39, 17.0835, 270);
        shootOffRobotSegment2End = poseFactory.of(108.39, 17.0835, 222);
        intakeFlowerStart = poseFactory.of(108.39, 17.0835, 222);
        intakeFlower = poseFactory.of(94.86, 13.88, 270);
        shootFlower1Start = poseFactory.of(94.86, 13.88, 270);
        shootFlower1 = poseFactory.of(108.3947, 17.0298, 222);
        intakeFlower2 = poseFactory.of(130.12, 94.8107, 0);
        intakeFlower2Control1 = poseFactory.of(109.0296, 99.7726, 0);
        intakeFlower2Segment1Start = poseFactory.of(130.12, 94.8107, 222);
        intakeFlower2Segment1End = poseFactory.of(130.12, 94.8107, 270);
        intakeFlower2Segment2Heading = poseFactory.of(130.12, 94.8107, 270);
        intakeFlower2Segment3Start = poseFactory.of(130.12, 94.8107, 270);
        intakeFlower2Segment3End = poseFactory.of(130.12, 94.8107, 0);
        intakeFlower2Segment4Heading = poseFactory.of(130.12, 94.8107, 0);
        shootFlower2 = poseFactory.of(90.6182, 133.328, 0);
        shootFlower2Control1 = poseFactory.of(102.6656, 101.0318, 0);
        intakeGarden = poseFactory.of(132, 133.55, 0);
        shootGarden = poseFactory.of(90.7747, 133.5037, 0);
        park = poseFactory.of(131.1671, 51.5483, -84.8899);
        parkControl1 = poseFactory.of(127.7691, 89.5465, 0);
        parkSegment1Heading = poseFactory.of(131.1671, 51.5483, 0);
        parkSegment2Start = poseFactory.of(131.1671, 51.5483, 0);
        parkSegment2End = poseFactory.of(131.1671, 51.5483, 305);
    }


    Pose startPose() {
        return start;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> follower.hold(start)),
                shoot("Shoot 4 preload", preloadShootMs, false),
                collectAndShootOffRobot(),
                collectAndShootFlower("flower", intakeFlower(), shootFlower1(), flower1ShootMs, true),
                collectAndShootFlower("flower 2", intakeFlower2(), shootFlower2(), flower2ShootMs, false),
                collectAndShoot("garden", intakeGarden(), gardenIntakeMs, shootGarden(), gardenShootMs, false),
                step("Park", this::stopMechanisms),
                followToEnd(park()),
                instant(() -> stage = "Complete")
        );
    }

    private Command collectAndShootOffRobot() {
        return sequential(
                step("Intake robot", () -> {
                    transfer.pollenBlock();
                    intake.intake();
                }),
                followToEnd(intakeRobot()),
                step("Intake off robot", () -> {
                    transfer.pollenBlock();
                    intake.intake();
                }),
                followToEnd(intakeoffRobot()),
                waitMs(robotIntakeMs),
                step("Shoot off robot - travel", () -> {
                    transfer.pollenBlock();
                    startFlywheels();
                }),
                AutoSequences.followWithFirstFlowerDrop(follower, shootOffRobot(), pushbackRamp::down),
                shoot("Shoot off robot", offRobotShootMs, false)
        );
    }

    private Command collectAndShoot(
            String label,
            Path pickup,
            double pickupWaitMs,
            Path scoring,
            double shootMs,
            boolean flowerNext
    ) {
        return sequential(
                step("Intake " + label, () -> {
                    transfer.pollenBlock();
                    intake.intake();
                }),
                followToEnd(pickup),
                waitMs(pickupWaitMs),
                step("Shoot " + label + " - travel", () -> {
                    transfer.pollenBlock();
                    startFlywheels();
                }),
                followToEnd(scoring),
                shoot("Shoot " + label, shootMs, flowerNext)
        );
    }

    private Command collectAndShootFlower(
            String flower,
            Path pickup,
            Path scoring,
            double shootMs,
            boolean flowerNext
    ) {
        return sequential(
                step("Intake " + flower, () -> {
                    transfer.pollenBlock();
                    intake.intake();
                    pushbackRamp.down();
                }),
                followToEnd(pickup),
                AutoSequences.intakeAtFlower(
                        flower,
                        follower,
                        intake,
                        name -> stage = name,
                        () -> flowerIntakeMs,
                        () -> flowerStrafeInches,
                        () -> flowerStrafePower,
                        telemetry
                ),
                step("Return from " + flower, () -> {
                    transfer.pollenBlock();
                    startFlywheels();
                }),
                AutoSequences.returnToShootingSpot(
                        followToEnd(scoring),
                        returnRampRaiseDelayMs,
                        pushbackRamp::up
                ),
                instant(intake::stop),
                shoot("Shoot " + flower, shootMs, flowerNext)
        );
    }

    @Override
    public void runOpMode() {
        AutoCache.clear();
        boolean autonomousStarted = false;
        Scheduler.reset();
        try {
            intake = new Intake(hardwareMap);
            transfer = new Transfer(hardwareMap);
            transfer.nectarBlock();
            pushbackRamp = new PushbackRamp(hardwareMap);
            pollenWheel = new FlywheelPollen(hardwareMap);
            nectarWheel = new FlywheelNectar(hardwareMap);
            leds = new LedLights(hardwareMap);
            leds.cycleColors(LED_CYCLE_SECONDS);
            stopMechanisms();

            follower = Constants.create(hardwareMap);
            follower.setPose(start);
            follower.update();

            while (opModeInInit() && !isStopRequested()) {
                leds.cycleColors(LED_CYCLE_SECONDS);
                idle();
            }
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            autonomousStarted = true;
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                leds.cycleColors(LED_CYCLE_SECONDS);
                AutoCache.save(follower.pose(), alliance);
                Scheduler.execute();
                pollenWheel.update();
                nectarWheel.update();

                telemetry.addData("Stage", stage);
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("Pollen RPM", pollenWheel.getRPM());
                telemetry.addData("Nectar RPM", nectarWheel.getRPM());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                telemetry.update();
                idle();
            }
        } finally {
            if (leds != null) {
                leds.disableLeds();
            }
            Scheduler.reset();
            stopMechanisms();
            if (follower != null) {
                follower.stop();
                follower.update();
                if (autonomousStarted) {
                    AutoCache.save(follower.pose(), alliance);
                }
            }
        }
    }

    private Command step(String name, Runnable action) {
        return AutoSequences.step(name, s -> stage = s, action);
    }

    private Command followToEnd(Path path) {
        return AutoSequences.followToEnd(follower, path);
    }

    private Command shoot(String name, double feedMs, boolean lowerFlowerMech) {
        return AutoSequences.shoot(
                name,
                feedMs,
                flywheelSpinupTimeoutMs,
                lowerFlowerMech,
                shootRampLowerDelayMs,
                s -> stage = s,
                this::startFlywheels,
                () -> pollenWheel.isAtSpeed(),
                () -> {
                    transfer.pollenRelease();
                    transfer.on();
                    intake.intake();
                },
                this::stopShooting,
                pushbackRamp::down
        );
    }

    private void startFlywheels() {
        pollenWheel.runAtRPM(pollenRPM);
        nectarWheel.runAtRPM(nectarRPM);
    }

    private void stopShooting() {
        if (transfer != null) {
            transfer.off();
            transfer.pollenBlock();
        }
    }

    private void stopMechanisms() {
        stopShooting();
        if (intake != null) {
            intake.stop();
        }
        if (pollenWheel != null) {
            pollenWheel.stop();
        }
        if (nectarWheel != null) {
            nectarWheel.stop();
        }
        if (pushbackRamp != null) {
            pushbackRamp.up();
        }
    }

    public Path intakeRobot() {
        return Paths.curve(start, intakeRobotControl1, intakeRobot).linear(start, intakeRobot);
    }

    public Path intakeoffRobot() {
        return Paths.line(intakeRobot, intakeoffRobot).constant(intakeoffRobot);
    }

    public Path shootOffRobot() {
        return Paths.curve(intakeoffRobot, shootOffRobotControl1, shootOffRobotControl2, shootOffRobot).heading(Interpolator.piecewise().until(0.5428, Interpolator.constant(shootOffRobotSegment1Heading)).until(1, Interpolator.linear(shootOffRobotSegment2Start, shootOffRobotSegment2End)));
    }

    public Path intakeFlower() {
        return Paths.line(intakeFlowerStart, intakeFlower).linear(intakeFlowerStart, intakeFlower);
    }

    public Path shootFlower1() {
        return Paths.line(shootFlower1Start, shootFlower1).linear(shootFlower1Start, shootFlower1);
    }

    public Path intakeFlower2() {
        return Paths.curve(shootFlower1, intakeFlower2Control1, intakeFlower2).heading(Interpolator.piecewise().until(0.1285, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End)).until(0.362, Interpolator.constant(intakeFlower2Segment2Heading)).until(0.809, Interpolator.linear(intakeFlower2Segment3Start, intakeFlower2Segment3End)).until(1, Interpolator.constant(intakeFlower2Segment4Heading)));
    }

    public Path shootFlower2() {
        return Paths.curve(intakeFlower2, shootFlower2Control1, shootFlower2).constant(shootFlower2);
    }

    public Path intakeGarden() {
        return Paths.line(shootFlower2, intakeGarden).constant(intakeGarden);
    }

    public Path shootGarden() {
        return Paths.line(intakeGarden, shootGarden).constant(shootGarden);
    }

    public Path park() {
        return Paths.curve(shootGarden, parkControl1, park).heading(Interpolator.piecewise().until(0.1218, Interpolator.constant(parkSegment1Heading)).until(0.2795, Interpolator.linear(parkSegment2Start, parkSegment2End)).until(1, Interpolator.tangent));
    }
}
