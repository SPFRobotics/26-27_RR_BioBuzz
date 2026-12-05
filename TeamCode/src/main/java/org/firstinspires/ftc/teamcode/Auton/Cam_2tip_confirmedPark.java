package org.firstinspires.ftc.teamcode.Auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
@Autonomous(name = "B- TwoTip Confirmed Park", group = "Blueton", preselectTeleOp = "TeleOp")
public class Cam_2tip_confirmedPark extends LinearOpMode {
    private static final double LED_CYCLE_SECONDS = 10.0;

    public static double cornerTravelRampLowerT = 0.7;
    // ~5% arc-length completion on intakeflower2() (~4.90% Blue, ~5.18% Red).
    public static double flower2TravelRampRaiseT = 0.026;
    public static double flower2TravelRampLowerT = 0.35;

    public static double pollenRPM = 2700;
    public static double nectarRPM = -6000;
    public static double flywheelSpinupTimeoutMs = 2000;
    public static double preloadShootMs = 1200;
    public static double cornerIntakeMs = 250;
    public static double cornerShootMs = 1200;
    public static double flowerShootMs = 1200;
    public static double flower2ShootMs = 1200;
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
    private final Pose intakeflower2;
    private final Pose intakeflower2Control1;
    private final Pose intakeflower2Segment1Start;
    private final Pose intakeflower2Segment1End;
    private final Pose intakeflower2Segment2Heading;
    private final Pose intakeFlower2;
    private final Pose intakeFlower2Control1;
    private final Pose intakeFlower2Segment1Heading;
    private final Pose intakeFlower2Segment2Start;
    private final Pose intakeFlower2Segment2End;
    private final Pose point7;
    private final Pose point7Control1;
    private final Pose point7Control2;
    private final Pose point7Segment1Start;
    private final Pose point7Segment1End;
    private final Pose point7Segment2Heading;
    private final Pose point8;

    public Cam_2tip_confirmedPark() {
        this(PoseFactory.degrees(), AutoCache.Alliance.BLUE);
    }

    protected Cam_2tip_confirmedPark(PoseFactory poseFactory, AutoCache.Alliance alliance) {
        this.alliance = alliance;
        start = poseFactory.of(89.8739, 133.7744, 0);
        intakeCorner = poseFactory.of(132, 132.5472, 0);
        shootCorner = poseFactory.of(108.39, 17.03, -142);
        // Bow the Red cross-field legs toward the perimeter for clearance at the hive feet.
        shootCornerControl1 = alliance == AutoCache.Alliance.RED
                ? new Pose(21, 25.9747, 0)
                : poseFactory.of(114.145, 118.0253, 0);
        shootCornerSegment1Heading = poseFactory.of(108.39, 17.03, 0);
        shootCornerSegment2Start = poseFactory.of(108.39, 17.03, 0);
        shootCornerSegment2End = poseFactory.of(108.39, 17.03, 218);
        shootCornerSegment3Heading = poseFactory.of(108.39, 17.03, -142);
        intakeFlowerStart = poseFactory.of(108.39, 17.03, 218);
        intakeFlower = poseFactory.of(95.3641, 14.84, 270);
        shootFlowerStart = poseFactory.of(95.3641, 14.84, 270);
        shootFlower = poseFactory.of(108.4676, 17.0661, 218);
        intakeflower2 = poseFactory.of(129.76, 94.6641, 0);
        intakeflower2Control1 = alliance == AutoCache.Alliance.RED
                ? new Pose(22, 44.7527, 0)
                : poseFactory.of(110.6325, 99.2473, 0);
        intakeflower2Segment1Start = poseFactory.of(129.76, 94.6641, 218);
        intakeflower2Segment1End = poseFactory.of(129.76, 94.6641, 0);
        intakeflower2Segment2Heading = poseFactory.of(129.76, 94.6641, 0);
        intakeFlower2 = poseFactory.of(108.6888, 17.4703, -142);
        intakeFlower2Control1 = alliance == AutoCache.Alliance.RED
                ? new Pose(22, 45.1956, 0)
                : poseFactory.of(110.842, 98.8044, 0);
        intakeFlower2Segment1Heading = poseFactory.of(108.6888, 17.4703, 0);
        intakeFlower2Segment2Start = poseFactory.of(108.6888, 17.4703, 0);
        intakeFlower2Segment2End = poseFactory.of(108.6888, 17.4703, 218);
        point7 = poseFactory.of(133.4396, 78.4905, -90);
        point7Control1 = poseFactory.of(102.8026, 100.0339, 0);
        point7Control2 = poseFactory.of(122.3196, 91.2908, 0);
        point7Segment1Start = poseFactory.of(133.4396, 78.4905, 218);
        point7Segment1End = poseFactory.of(133.4396, 78.4905, 270);
        point7Segment2Heading = poseFactory.of(133.4396, 78.4905, -90);
        point8 = poseFactory.of(133.7912, 49.5931, 270);
    }

    Pose startPose() {
        return start;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    follower.hold(start);
                    transfer.pollenBlock();
                    transfer.on();
                }),
                shoot("Shoot 4 preload", preloadShootMs, false),
                collectAndShootCorner(),
                collectAndShootFlower("flower", followToEnd(intakeFlower()), shootFlower(), flowerShootMs, false),
                // intakeflower2() drives to the 2nd flower; intakeFlower2() returns to the shooting spot.
                collectAndShootFlower(
                        "flower 2",
                        AutoSequences.followWithRampUpWindow(
                                follower,
                                intakeflower2(),
                                () -> flower2TravelRampRaiseT,
                                () -> flower2TravelRampLowerT,
                                pushbackRamp::up,
                                pushbackRamp::down
                        ),
                        intakeFlower2(),
                        flower2ShootMs,
                        true
                ),
                step("Park - approach", this::stopMechanisms),
                followToEnd(path7()),
                instant(() -> stage = "Park"),
                followToEnd(path8()),
                instant(() -> stage = "Complete")
        );
    }

    private Command collectAndShootCorner() {
        return sequential(
                step("Intake corner", () -> {
                    transfer.pollenBlock();
                    transfer.on();
                    intake.intake();
                }),
                followToEnd(intakeCorner()),
                waitMs(cornerIntakeMs),
                step("Shoot corner - travel", () -> {
                    transfer.pollenBlock();
                    transfer.on();
                    startFlywheels();
                }),
                parallel(
                        followToEnd(shootCorner()),
                        sequential(
                                waitUntil(() -> follower.parametricCompletion() >= cornerTravelRampLowerT
                                        || !follower.isBusy()),
                                instant(pushbackRamp::down)
                        )
                ),
                shoot("Shoot corner", cornerShootMs, false)
        );
    }

    private Command collectAndShootFlower(
            String flower,
            Command pickupDrive,
            Path scoring,
            double shootMs,
            boolean raiseRampOnReturn
    ) {
        Command returnDrive = raiseRampOnReturn
                ? AutoSequences.returnToShootingSpot(
                        followToEnd(scoring),
                        returnRampRaiseDelayMs,
                        pushbackRamp::up
                )
                : followToEnd(scoring);
        return sequential(
                step("Intake " + flower, () -> {
                    transfer.pollenBlock();
                    transfer.on();
                    intake.intake();
                    pushbackRamp.down();
                }),
                pickupDrive,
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
                    transfer.on();
                    startFlywheels();
                }),
                returnDrive,
                instant(intake::stop),
                shoot("Shoot " + flower, shootMs, false)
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
                    telemetry.addData("Current path T", follower.parametricCompletion());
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
            transfer.pollenBlock();
        }
    }

    private void stopMechanisms() {
        stopShooting();
        if (transfer != null) {
            transfer.off();
        }
        if (intake != null) {
            //intake.stop();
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

    public Path intakeflower2() {
        return Paths.curve(shootFlower, intakeflower2Control1, intakeflower2).heading(Interpolator.piecewise().until(0.5548, Interpolator.linear(intakeflower2Segment1Start, intakeflower2Segment1End)).until(1, Interpolator.constant(intakeflower2Segment2Heading)));
    }

    public Path intakeFlower2() {
        return Paths.curve(intakeflower2, intakeFlower2Control1, intakeFlower2).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(intakeFlower2Segment1Heading)).until(1, Interpolator.linear(intakeFlower2Segment2Start, intakeFlower2Segment2End)));
    }

    public Path path7() {
        return Paths.curve(intakeFlower2, point7Control1, point7Control2, point7).heading(Interpolator.piecewise().until(0.3336, Interpolator.linear(point7Segment1Start, point7Segment1End)).until(1, Interpolator.constant(point7Segment2Heading)));
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }
}
