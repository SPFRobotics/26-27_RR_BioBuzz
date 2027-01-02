package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Auton.PPs.Parkb_b;
import org.firstinspires.ftc.teamcode.Auton.PPs.Parkb_r;
import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;
import org.firstinspires.ftc.teamcode.Subsystems.FlywheelPollen;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.PushbackRamp;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Subsystems.TurretPair;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;
import org.firstinspires.ftc.teamcode.Utilities.LedLights;
import org.firstinspires.ftc.teamcode.Utilities.MatchBuzzers;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOpOnePlayer", group = "TeleOp")
public class TeleOnePlayer extends OpMode {
    private static final double PRECISION_DRIVE_SCALE = 0.35;
    private static final double PRECISION_TRIGGER_THRESHOLD = 0.1;
    private static final double POLLEN_RPM = 2100;
    private static final double NECTAR_RPM = 2150;

    private Follower follower;
    private Intake intake;
    private LedLights leds;
    private MatchBuzzers matchBuzzers;
    private Limelight limelight;
    private PushbackRamp pushbackRamp;
    private Transfer transfer;
    private FlywheelPollen pollenWheel;
    private FlywheelNectar nectarWheel;
    private TurretPair turrets;
    private TurretOffsetTuner offsetTuner;
    private OnePlayerControls controls;
    private Alliance driveAlliance;
    private boolean hasAutoPose;
    private double fieldCentricHeadingOffset;

    @Override
    public void init() {
        offsetTuner = new TurretOffsetTuner(FtcDashboard.getInstance());
        intake = new Intake(hardwareMap);
        pollenWheel = new FlywheelPollen(hardwareMap);
        nectarWheel = new FlywheelNectar(hardwareMap);
        transfer = new Transfer(hardwareMap);
        pushbackRamp = new PushbackRamp(hardwareMap);
        leds = new LedLights(hardwareMap);
        matchBuzzers = new MatchBuzzers(gamepad1);
        stopAll();
        leds.setColors(LedLights.RED, LedLights.RED);

        follower = Constants.create(hardwareMap);
        AutoCache.Snapshot handoff = AutoCache.consumeSnapshot();
        hasAutoPose = handoff.pose != null;
        setStartPose(hasAutoPose ? handoff.pose : Pose.zero(), handoff.alliance);
    }

    private void setStartPose(Pose pose, Alliance alliance) {
        if (limelight != null) limelight.stop();
        if (turrets != null) turrets.stop();
        driveAlliance = alliance;
        follower.setPose(pose);
        turrets = new TurretPair(hardwareMap, alliance);
        limelight = new Limelight(hardwareMap, new Limelight.Config(), alliance);
        limelight.start();
    }

    @Override
    public void init_loop() {
        if (!hasAutoPose) {
            telemetry.addLine("At Backwards Park start? D-pad Left = Red, Right = Blue");
            if (gamepad1.dpad_left && driveAlliance != Alliance.RED) {
                setStartPose(Parkb_r.START, Alliance.RED);
            } else if (gamepad1.dpad_right && driveAlliance != Alliance.BLUE) {
                setStartPose(Parkb_b.START, Alliance.BLUE);
            }
        }
        follower.update();
        turrets.update(follower.pose());
        limelight.update();
        telemetry.addData("Start", hasAutoPose ? "From autonomous" : "Standalone");
        telemetry.addData("Alliance", driveAlliance);
        telemetry.addData("Pose", follower.pose());
        if (!hasAutoPose && driveAlliance == Alliance.UNKNOWN) {
            telemetry.addLine("Using (0, 0, 0). Hive aim needs an accurate field pose.");
        }
        telemetry.addLine("PLAY starts turret tracking. Gates closed, flywheels off.");
        telemetry.addData("Dashboard / TurretOffsetTuner", TurretOffsetTuner.enabled ? "Enabled" : "Off");
        telemetry.addLine("Gamepad 1 | Left stick drive, right stick turn, LT precision");
        telemetry.addLine("Options resets drive heading when facing the driver station");
        turrets.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        stopAll();
        controls = new OnePlayerControls(gamepad1);
        fieldCentricHeadingOffset = driveAlliance == Alliance.RED ? Math.PI : 0.0;
        turrets.trackHive();
        matchBuzzers.start();
    }

    @Override
    public void loop() {
        boolean wasTracking = controls.tracking;
        controls.update(gamepad1, getRuntime());
        drive();
        if (controls.tracking) turrets.trackHive(controls.cell);
        else if (wasTracking) turrets.stop();
        offsetTuner.update(turrets, follower.pose(), controls.tracking, getRuntime(), telemetry);

        updateCollection();
        updateFlywheels();
        if (controls.rampDown) pushbackRamp.down();
        else pushbackRamp.up();
        matchBuzzers.update();
        addControlTelemetry();
        telemetry.update();
    }

    private void drive() {
        if (controls.resetHeading) {
            // Recalibrate with the robot's front pointing toward the driver station.
            fieldCentricHeadingOffset = Math.PI - follower.pose().heading();
        }
        double scale = gamepad1.left_trigger > PRECISION_TRIGGER_THRESHOLD
                ? PRECISION_DRIVE_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;
        double strafe = -gamepad1.left_stick_x * scale;
        double heading = follower.pose().heading() + fieldCentricHeadingOffset;
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        limelight.update();
        follower.manual(forward * cos + strafe * sin, -forward * sin + strafe * cos,
                limelight.driveTurn(gamepad1.dpad_left, -gamepad1.right_stick_x, scale));
        follower.update();
    }

    private void updateCollection() {
        if (controls.reversePower != 0) {
            intake.setPower(controls.reversePower);
            transfer.setPower(-1);
        } else {
            if (controls.intakeEnabled) intake.intake();
            else intake.stop();
            if (controls.transferEnabled) transfer.on();
            else transfer.off();
        }

        if (controls.nectarOpen()) transfer.nectarOpen();
        else transfer.nectarClose();
        if (controls.pollenOpen()) transfer.pollenOpen();
        else transfer.pollenClose();
        leds.setColors(controls.nectarOpen() ? LedLights.BLUE : LedLights.RED,
                controls.pollenOpen() ? LedLights.YELLOW : LedLights.RED);
    }

    private void updateFlywheels() {
        Pose pose = follower.pose();
        boolean validPose = Double.isFinite(pose.x()) && Double.isFinite(pose.y());
        if (validPose && controls.runPollen()) {
            pollenWheel.runAtRPM(POLLEN_RPM);
            pollenWheel.update();
        } else {
            pollenWheel.stop();
        }
        if (validPose && controls.runNectar()) {
            nectarWheel.runAtRPM(NECTAR_RPM);
            nectarWheel.update();
        } else {
            nectarWheel.stop();
        }
    }

    private void addControlTelemetry() {
        boolean reverse = controls.reversePower != 0;
        telemetry.addData("L1 / LB Nectar", controls.nectarOpen() ? "Open" : "Closed");
        telemetry.addData("R1 / RB Pollen", controls.pollenOpen() ? "Open" : "Closed");
        telemetry.addData("R2 / RT Both gates", controls.bothGates ? "Open" : "Hold to open");
        telemetry.addData("R3 Turrets", controls.tracking ? "Tracking" : "Off");
        telemetry.addData("L3 Cell", controls.cell == null ? "Auto" : controls.cell);
        telemetry.addData("D-pad Down Flywheels", controls.flywheelsEnabled ? "On" : "Off");
        telemetry.addData("Share / Back Select wheel", controls.wheels);
        telemetry.addData("RPM actual / target", "N %.0f / %.0f   P %.0f / %.0f",
                nectarWheel.getRPM(), nectarWheel.getTargetRPM(),
                pollenWheel.getRPM(), pollenWheel.getTargetRPM());
        telemetry.addData("Square / X Intake", reverse ? "Reverse" : controls.intakeEnabled ? "On" : "Off");
        telemetry.addData("D-pad Right Transfer", reverse ? "Reverse" : controls.transferEnabled ? "On" : "Off");
        telemetry.addLine("Reverse both | Hold Triangle / Y or tap Circle / B for 100 ms");
        telemetry.addData("Cross / A Pushback ramp", controls.rampDown ? "Down" : "Up");
        telemetry.addData("D-pad Left Hold tag aim", limelight.getResult().status);
        telemetry.addLine("L2 / LT precision | Options / Start reset drive heading");
        telemetry.addData("Pose", follower.pose());
        matchBuzzers.addTelemetry(telemetry);
        turrets.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        TurretOffsetTuner.enabled = false;
        stopAll();
        if (matchBuzzers != null) matchBuzzers.stop();
        if (leds != null) leds.disableLeds();
        try {
            if (follower != null) {
                follower.stop();
                follower.update();
            }
        } finally {
            if (limelight != null) limelight.stop();
        }
    }

    private void stopAll() {
        if (turrets != null) turrets.stop();
        if (pushbackRamp != null) pushbackRamp.up();
        if (transfer != null) {
            transfer.off();
            transfer.nectarClose();
            transfer.pollenClose();
        }
        if (intake != null) intake.stop();
        if (pollenWheel != null) pollenWheel.stop();
        if (nectarWheel != null) nectarWheel.stop();
    }
}
