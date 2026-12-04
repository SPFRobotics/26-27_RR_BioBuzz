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
@Autonomous(name = "B- 3Tip Partner Park", group = "Blueton", preselectTeleOp = "TeleOp")
public class Cam_3Tip_If_partner_has_park extends LinearOpMode {
    private static final double LED_CYCLE_SECONDS = 10.0;

    public static double pollenRPM = 2700;
    public static double nectarRPM = -6000;
    public static double flywheelSpinupTimeoutMs = 2000;
    public static double preloadShootMs = 900;
    public static double cornerIntakeMs = 250;
    public static double cornerShootMs = 1200;
    public static double flowerShootMs = 900;
    public static double robotIntakeMs = 250;
    public static double robotShootMs = 900;
    public static double flower2ShootMs = 900;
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
    private final Pose intakeCorner;
    private final Pose shootCorner;
    private final Pose shootCornerControl1;
    private final Pose shootCornerSegment1Heading;
    private final Pose shootCornerSegment2Start;
    private final Pose shootCornerSegment2End;
    private final Pose shootCornerSegment3Heading;
    private final Pose intakeFlowerStart;
    private final Pose intakeFlower;
    private final Pose shootFlowerStart;
    private final Pose shootFlower;
    private final Pose intakeRobot;
    private final Pose intakeRobotControl1;
    private final Pose intakeRobotSegment1Start;
    private final Pose intakeRobotSegment1End;
    private final Pose intakeRobotSegment2Heading;
    private final Pose shootRobotStart;
    private final Pose shootRobot;
    private final Pose shootRobotControl1;
    private final Pose intakeFlower2;
    private final Pose intakeFlower2Control1;
    private final Pose intakeFlower2Segment1Start;
    private final Pose intakeFlower2Segment1End;
    private final Pose intakeFlower2Segment2Heading;
    private final Pose shootFlower2;
    private final Pose shootFlower2Segment1Heading;
    private final Pose shootFlower2Segment2Start;
    private final Pose shootFlower2Segment2End;
    private final Pose park;
    private final Pose parkControl1;
    private final Pose parkSegment1Heading;
    private final Pose parkSegment2Start;
    private final Pose parkSegment2End;

    public Cam_3Tip_If_partner_has_park() {
        this(PoseFactory.degrees(), AutoCache.Alliance.BLUE);
    }

    protected Cam_3Tip_If_partner_has_park(PoseFactory poseFactory, AutoCache.Alliance alliance) {
        this.alliance = alliance;
        start = poseFactory.of(89.8739, 133.7744, 0);
        intakeCorner = poseFactory.of(132.5, 132.5472, 0);
        shootCorner = poseFactory.of(108.39, 17.03, -140);
        // Make extra room between the cross-field leg and the Red hive feet.
        shootCornerControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(21, 25.9747, 0)
                : poseFactory.of(114.145, 118.0253, 0);
        shootCornerSegment1Heading = poseFactory.of(108.39, 17.03, 0);
        shootCornerSegment2Start = poseFactory.of(108.39, 17.03, 0);
        shootCornerSegment2End = poseFactory.of(108.39, 17.03, 220);
        shootCornerSegment3Heading = poseFactory.of(108.39, 17.03, -140);
        intakeFlowerStart = poseFactory.of(108.39, 17.03, 220);
        intakeFlower = poseFactory.of(95.3641, 14.84, 270);
        shootFlowerStart = poseFactory.of(95.3641, 14.84, 270);
        shootFlower = poseFactory.of(108.4676, 17.0661, 220);
        intakeRobot = poseFactory.of(129.7954, 65.564, 0);
        intakeRobotControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(22, 72.7822, 0)
                : poseFactory.of(110.737, 71.2178, 0);
        intakeRobotSegment1Start = poseFactory.of(129.7954, 65.564, 220);
        intakeRobotSegment1End = poseFactory.of(129.7954, 65.564, 0);
        intakeRobotSegment2Heading = poseFactory.of(129.7954, 65.564, 0);
        shootRobotStart = poseFactory.of(129.7954, 65.564, 0);
        shootRobot = poseFactory.of(108.48, 124.5, -27);
        shootRobotControl1 = poseFactory.of(121.5736, 84.9933, 0);
        intakeFlower2 = poseFactory.of(126.5, 94.2608, 0);
        intakeFlower2Control1 = poseFactory.of(115.8626, 97.3869, 0);
        intakeFlower2Segment1Start = poseFactory.of(126.5, 94.2608, -27);
        intakeFlower2Segment1End = poseFactory.of(126.5, 94.2608, 0);
        intakeFlower2Segment2Heading = poseFactory.of(128, 94.2608, 0);
        shootFlower2 = poseFactory.of(108.48, 124.5, -27);
        shootFlower2Segment1Heading = poseFactory.of(108.48, 124.5, 0);
        shootFlower2Segment2Start = poseFactory.of(108.48, 124.5, 0);
        shootFlower2Segment2End = poseFactory.of(108.48, 124.5, -27);
        park = poseFactory.of(131.4549, 46.5638, -87.2537);
        parkControl1 = poseFactory.of(129.5211, 86.876, 0);
        parkSegment1Heading = poseFactory.of(131.4549, 46.5638, -27);
        parkSegment2Start = poseFactory.of(131.4549, 46.5638, -27);
        parkSegment2End = poseFactory.of(131.4549, 46.5638, 305);
    }




    Pose startPose() {
        return start;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> follower.hold(start)),
                shoot("Shoot 4 preload", preloadShootMs, false),
                collectAndShoot("corner", intakeCorner(), cornerIntakeMs,
                        AutoSequences.followWithFirstFlowerDrop(follower, shootCorner(), pushbackRamp::down),
                        cornerShootMs, false),
                collectAndShootFlower("flower", intakeFlower(), shootFlower(), flowerShootMs, false),
                collectAndShoot("robot", intakeRobot(), robotIntakeMs,
                        followToEnd(shootRobot()), robotShootMs, true),
                collectAndShootFlower("flower 2", intakeFlower2(), shootFlower2(), flower2ShootMs, false),
                step("Park", this::stopMechanisms),
                followToEnd(park()),
                instant(() -> stage = "Complete")
        );
    }

    private Command collectAndShoot(
            String label,
            Path pickup,
            double pickupWaitMs,
            Command travelToScore,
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
                travelToScore,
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

    public Path intakeCorner() {
        return Paths.line(start, intakeCorner).constant(intakeCorner);
    }

    public Path shootCorner() {
        return Paths.curve(intakeCorner, shootCornerControl1, shootCorner).heading(Interpolator.piecewise().until(0.4186, Interpolator.constant(shootCornerSegment1Heading)).until(0.8454, Interpolator.linear(shootCornerSegment2Start, shootCornerSegment2End)).until(1, Interpolator.constant(shootCornerSegment3Heading)));
    }

    public Path intakeFlower() {
        return Paths.line(intakeFlowerStart, intakeFlower).linear(intakeFlowerStart, intakeFlower);
    }

    public Path shootFlower() {
        return Paths.line(shootFlowerStart, shootFlower).linear(shootFlowerStart, shootFlower);
    }

    public Path intakeRobot() {
        return Paths.curve(shootFlower, intakeRobotControl1, intakeRobot).heading(Interpolator.piecewise().until(0.5548, Interpolator.linear(intakeRobotSegment1Start, intakeRobotSegment1End)).until(1, Interpolator.constant(intakeRobotSegment2Heading)));
    }

    public Path shootRobot() {
        return Paths.curve(shootRobotStart, shootRobotControl1, shootRobot).linear(shootRobotStart, shootRobot);
    }

    public Path intakeFlower2() {
        return Paths.curve(shootRobot, intakeFlower2Control1, intakeFlower2).heading(Interpolator.piecewise().until(0.4645, Interpolator.linear(intakeFlower2Segment1Start, intakeFlower2Segment1End)).until(1, Interpolator.constant(intakeFlower2Segment2Heading)));
    }

    public Path shootFlower2() {
        return Paths.line(intakeFlower2, shootFlower2).heading(Interpolator.piecewise().until(0.2764, Interpolator.constant(shootFlower2Segment1Heading)).until(1, Interpolator.linear(shootFlower2Segment2Start, shootFlower2Segment2End)));
    }

    public Path park() {
        if (alliance == AutoCache.Alliance.RED) {
            // Turn continuously from the final shot heading into the park heading.
            return Paths.curve(shootFlower2, parkControl1, park).linear(shootFlower2, park);
        }
        return Paths.curve(shootFlower2, parkControl1, park).heading(Interpolator.piecewise().until(0.0918, Interpolator.constant(parkSegment1Heading)).until(0.2404, Interpolator.linear(parkSegment2Start, parkSegment2End)).until(1, Interpolator.tangent));
    }
}
