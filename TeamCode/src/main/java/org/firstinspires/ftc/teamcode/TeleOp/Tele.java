package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;
import org.firstinspires.ftc.teamcode.Subsystems.FlywheelPollen;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Lift;
import org.firstinspires.ftc.teamcode.Subsystems.PushbackRamp;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache;
import org.firstinspires.ftc.teamcode.Utilities.LedLights;
import org.firstinspires.ftc.teamcode.Utilities.OdomAim;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOp", group = "TeleOp")
public class Tele extends OpMode {
    private static final double PRECISION_DRIVE_SCALE = 0.35;
    private static final double PRECISION_TRIGGER_THRESHOLD = 0.1;
    private static final double REVERSE_PULSE_SECONDS = 0.1;
    // Matches Cam_2tip_confimed / RedCamTwoTipConfirmed start poses for standalone TeleOp practice.
    private static final Pose BLUE_START_POSE = new Pose(89.8739, 133.7744, 0.0);
    private static final Pose RED_START_POSE = new Pose(54.1261, 10.2256, Math.PI);
    boolean fieldCentric = true;

    private Follower follower;
    private Intake intake;
    private LedLights leds;
    private OdomAim odomAim;
    private Lift lift;

    private Transfer transfer;
    private PushbackRamp pushbackRamp;
    private FlywheelPollen pollenWheel;
    private FlywheelNectar nectarWheel;
    private boolean intakeEnabled;
    private boolean intakeReversed;
    private boolean flywheelEnabled;
    private boolean outtakeReversed;
    private boolean transferEnabled;
    private boolean nectarGateClosed = true;
    private boolean pollenGateClosed = true;
    private boolean pushbackRampDown;
    private boolean liftTargetRaised;
    private boolean previousLiftButton;
    private boolean previousIntakeButton;
    private boolean previousReversePulseButton;
    private double reversePulseEndTime;
    private boolean previousFlywheelButton;
    private boolean previousTransferButton;
    private boolean previousPushbackRampButton;
    private boolean previousHeadingResetButton;
    private boolean previousInitRedButton;
    private boolean previousInitBlueButton;
    private boolean hasFieldPose;
    private String poseSource = "UNLOCALIZED";
    private AutoCache.Alliance driveAlliance = AutoCache.Alliance.UNKNOWN;
    private double fieldCentricHeadingOffset;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        pollenWheel = new FlywheelPollen(hardwareMap);
        nectarWheel = new FlywheelNectar(hardwareMap);
        transfer = new Transfer(hardwareMap);
        pushbackRamp = new PushbackRamp(hardwareMap);
        lift = new Lift(hardwareMap);
        leds = new LedLights(hardwareMap);
        stopAll();
        updateLeds();

        follower = Constants.create(hardwareMap);
        AutoCache.Snapshot handoff = AutoCache.peekSnapshot();
        driveAlliance = handoff.alliance;
        Pose startPose = handoff.pose;
        hasFieldPose = startPose != null;
        poseSource = hasFieldPose ? "Cached (" + driveAlliance + ")" : "UNLOCALIZED";
        follower.setPose(hasFieldPose ? startPose : Pose.zero());
        follower.update();
        odomAim = new OdomAim(follower::pose, new OdomAim.Config(), driveAlliance);
        odomAim.update();
        previousInitRedButton = false;
        previousInitBlueButton = false;
    }

    @Override
    public void init_loop() {
        boolean initRedButton = gamepad1.dpad_left;
        boolean initBlueButton = gamepad1.dpad_right;
        if (initRedButton && !previousInitRedButton) {
            seedFieldPose(RED_START_POSE, AutoCache.Alliance.RED, "Init Red start");
        } else if (initBlueButton && !previousInitBlueButton) {
            seedFieldPose(BLUE_START_POSE, AutoCache.Alliance.BLUE, "Init Blue start");
        }
        previousInitRedButton = initRedButton;
        previousInitBlueButton = initBlueButton;

        updateLeds();
        follower.update();
        odomAim.update();
        lift.update();
        addControlTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        intakeEnabled = false;
        intakeReversed = false;
        outtakeReversed = false;
        transferEnabled = false;
        nectarGateClosed = true;
        pollenGateClosed = true;
        pushbackRampDown = false;
        liftTargetRaised = false;
        previousLiftButton = gamepad1.dpad_up;
        previousIntakeButton = false;
        previousReversePulseButton = false;
        reversePulseEndTime = 0.0;
        previousFlywheelButton = gamepad2.dpad_up;
        previousTransferButton = false;
        previousPushbackRampButton = false;
        previousHeadingResetButton = false;
        // Blue's existing field directions are correct; red drivers face the opposite way.
        fieldCentricHeadingOffset = driveAlliance == AutoCache.Alliance.RED ? Math.PI : 0.0;
        stopAll();
        flywheelEnabled = true;
        odomAim.update();
        updateFlywheels(getDistanceToTarget());
        updateLeds();
    }

    @Override
    public void loop() {
        boolean headingResetButton = gamepad1.options;
        if (headingResetButton && !previousHeadingResetButton) {
            // Recalibrate with the robot's front pointing toward the driver station.
            fieldCentricHeadingOffset = Math.toRadians(180) - follower.pose().heading();
        }
        previousHeadingResetButton = headingResetButton;

        double driveScale = gamepad1.left_trigger > PRECISION_TRIGGER_THRESHOLD
                ? PRECISION_DRIVE_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * driveScale;
        double strafe = -gamepad1.left_stick_x * driveScale;
        if (fieldCentric) {
            double heading = follower.pose().heading() + fieldCentricHeadingOffset;
            double robotForward = forward * Math.cos(heading) + strafe * Math.sin(heading);
            strafe = -forward * Math.sin(heading) + strafe * Math.cos(heading);
            forward = robotForward;
        }
        odomAim.update();
        follower.manual(
                forward,
                strafe,
                odomAim.driveTurn(gamepad1.left_bumper, -gamepad1.right_stick_x, driveScale));
        follower.update();
        if (hasFieldPose) {
            AutoCache.save(follower.pose(), driveAlliance);
        }

        boolean intakeButton = gamepad1.square;
        boolean reversePulseButton = gamepad1.circle;
        boolean flywheelButton = gamepad2.dpad_up;
        boolean outtakeReverseButton = gamepad2.touchpad;
        boolean transferButton = gamepad2.y;
        boolean nectarGateButton = gamepad2.left_bumper;
        boolean pollenGateButton = gamepad2.right_bumper;
        boolean liftButton = gamepad1.dpad_up;
        boolean pushbackRampButton = gamepad1.a;
        intake.setReverseSpeed(-1);
        double now = getRuntime();
        if (reversePulseButton && !previousReversePulseButton) {
            reversePulseEndTime = now + REVERSE_PULSE_SECONDS;
            intake.setReverseSpeed(-0.5);
        }
        boolean reverseRequested = gamepad1.right_bumper || now < reversePulseEndTime;

        // Preserve the normal settings throughout reverse, including its release loop.
        if (!reverseRequested && !intakeReversed) {
            if (intakeButton && !previousIntakeButton) {
                intakeEnabled = !intakeEnabled;
            }
            if (transferButton && !previousTransferButton) {
                transferEnabled = !transferEnabled;
            }
        }
        intakeReversed = reverseRequested;
        outtakeReversed = outtakeReverseButton;
        nectarGateClosed = !nectarGateButton;
        pollenGateClosed = !pollenGateButton;
        if (flywheelButton && !previousFlywheelButton) {
            flywheelEnabled = !flywheelEnabled;
        }
        if (pushbackRampButton && !previousPushbackRampButton) {
            pushbackRampDown = !pushbackRampDown;
        }
        if (liftButton && !previousLiftButton) {
            // Toggle the requested endpoint, even if the last move stalled or timed out.
            liftTargetRaised = !liftTargetRaised;
            if (liftTargetRaised) {
                lift.up();
            } else {
                lift.down();
            }
        }

        previousIntakeButton = intakeButton;
        previousReversePulseButton = reversePulseButton;
        previousFlywheelButton = flywheelButton;
        previousTransferButton = transferButton;
        previousPushbackRampButton = pushbackRampButton;
        previousLiftButton = liftButton;

        if (intakeReversed) {
            transfer.setPower(-1);
        } else if (transferEnabled) {
            transfer.on();
        } else {
            transfer.off();
        }
        if (nectarGateClosed) {
            transfer.nectarBlock();
        } else {
            transfer.nectarRelease();
        }
        if (pollenGateClosed) {
            transfer.pollenBlock();
        } else {
            transfer.pollenRelease();
        }
        if (pushbackRampDown) {
            pushbackRamp.down();
        } else {
            pushbackRamp.up();
        }

        if (intakeReversed) {
            intake.outtake();
        } else if (intakeEnabled) {
            intake.intake();
        } else {
            intake.stop();
        }

        double distance = getDistanceToTarget();
        updateFlywheels(distance);
        lift.update();
        updateLeds();

        addControlTelemetry();
        telemetry.addData("Target distance (in)", distance);
        telemetry.addData("pollenWheel target RPM", pollenWheel.getTargetRPM());
        telemetry.addData("pollenWheel actual RPM", pollenWheel.getRPM());
        telemetry.addData("nectarWheel target RPM", nectarWheel.getTargetRPM());
        telemetry.addData("nectarWheel actual RPM", nectarWheel.getRPM());
        telemetry.update();
    }

    private void updateFlywheels(double distance) {
        if (outtakeReversed) {
            pollenWheel.setPower(-1.0);
            nectarWheel.setPower(-1.0);
        } else if (flywheelEnabled && Double.isFinite(distance) && distance >= 0.0) {
            pollenWheel.runAtRPM(2700);
            nectarWheel.runAtRPM(3525);
        } else {
            pollenWheel.stop();
            nectarWheel.stop();
        }
        pollenWheel.update();
        nectarWheel.update();
    }

    private void updateLeds() {
        leds.setColors(nectarGateClosed ? LedLights.RED : LedLights.BLUE,
                pollenGateClosed ? LedLights.RED : LedLights.YELLOW);
    }

    private void addControlTelemetry() {
        telemetry.addData("GP1 X / Square - Intake", intakeEnabled ? "On" : "Off");
        telemetry.addLine("GP1 B / Circle: reverse 100 ms; RB / R1: hold to reverse");
        telemetry.addData("Reverse intake + transfer", intakeReversed ? "Reversing" : "Inactive");
        telemetry.addData("GP1 A / Cross - Pushback ramp", pushbackRampDown ? "Down" : "Up");
        telemetry.addData("GP1 D-pad Up - Lift target", liftTargetRaised ? "Up" : "Down");
        telemetry.addData("Lift status", lift.getStatus());
        telemetry.addData("Lift encoder (V)", lift.getLastEncoderVoltage());
        telemetry.addData("Lift power", lift.getCommandedPower());

        telemetry.addData("GP2 D-pad Up - Flywheels", outtakeReversed ? "Reverse (-1.0)" : (flywheelEnabled ? "On" : "Off"));
        telemetry.addData("GP2 Touchpad (hold) - Reverse outtake", outtakeReversed ? "Reversing (-1.0)" : "Inactive");
        telemetry.addData("GP2 LB / L1 (hold) - Nectar gate", nectarGateClosed ? "Closed" : "Open");
        telemetry.addData("GP2 RB / R1 (hold) - Pollen gate", pollenGateClosed ? "Closed" : "Open");
        telemetry.addData("Odom pose", hasFieldPose
                ? poseSource
                : "UNLOCALIZED (0,0) - run Auto or GP1 D-pad Left(Red)/Right(Blue) in init");
        telemetry.addData("Robot pose", follower.pose());
        telemetry.addLine("GP1 Options - Reset drive reference (robot facing driver station)");
        telemetry.addData("GP1 LB / L1 - Hold to aim", gamepad1.left_bumper ? "Held" : "Manual turn");
        odomAim.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        if (leds != null) {
            leds.disableLeds();
        }
        intakeEnabled = false;
        intakeReversed = false;
        reversePulseEndTime = 0.0;
        flywheelEnabled = false;
        outtakeReversed = false;
        transferEnabled = false;
        nectarGateClosed = true;
        pollenGateClosed = true;
        pushbackRampDown = false;
        stopAll();

        try {
            if (follower != null) {
                follower.stop();
                follower.update();
                if (hasFieldPose) {
                    AutoCache.save(follower.pose(), driveAlliance);
                }
            }
        } finally {
            if (odomAim != null) {
                odomAim.reset();
            }
        }
    }

    private void seedFieldPose(Pose pose, AutoCache.Alliance alliance, String source) {
        driveAlliance = alliance;
        hasFieldPose = true;
        poseSource = source + " (" + alliance + ")";
        follower.setPose(pose);
        follower.update();
        odomAim = new OdomAim(follower::pose, new OdomAim.Config(), driveAlliance);
        odomAim.update();
        AutoCache.save(pose, alliance);
    }

    private double getDistanceToTarget() {
        return odomAim.getResult().distanceInches;
    }

    private void stopAll() {
        if (lift != null) {
            lift.stop();
        }
        if (pushbackRamp != null) {
            pushbackRamp.up();
        }
        if (transfer != null) {
            transfer.off();
            transfer.closeGates();
        }
        if (intake != null) {
            intake.stop();
        }
        if (pollenWheel != null) {
            pollenWheel.stop();
            nectarWheel.stop();
        }
    }
}
