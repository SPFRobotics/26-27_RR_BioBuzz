package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

/** Simple test OpMode for the pollen turret (manual stick, zero, and angle hold). */
@Config
@Utility(name = "Pollen Turret Test")
public class PollenTurretTest extends OpMode {
    public static double targetAngleDeg = 0.0;
    public static boolean holdTarget = false;
    public static double manualMaxPower = 1.0;

    public static boolean manualrun = false;
    private static final double STICK_DEADBAND = 0.1;

    private final TurretTestBench.VelocityTracker velocity = new TurretTestBench.VelocityTracker();
    private double unwrappedAngle = Double.NaN;
    private CRServo servo1;
    private CRServo servo2;
    private Turret turret;

    private boolean wasHolding;
    private boolean prevA;

    private boolean prevX;
    private boolean prevDpadUp;
    private boolean prevDpadDown;
    private boolean prevDpadLeft;
    private boolean prevDpadRight;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        holdTarget = false;
        wasHolding = false;

        AnalogInput encoder = hardwareMap.get(AnalogInput.class, Turret.POLLEN_ENCODER_PORT);
        servo1 = hardwareMap.get(CRServo.class, "pollenTurret1");
        servo2 = hardwareMap.get(CRServo.class, "pollenTurret2");
        turret = new Turret(
                Turret.POLLEN,
                Alliance.BLUE,
                encoder::getVoltage,
                servo1::setPower,
                servo2::setPower,
                System::nanoTime);

        showTelemetry("Idle", turret.getLastEncoderVoltage(), turret.getAngleDegrees(), 0.0);
    }

    @Override
    public void init_loop() {
        turret.update(null);
        showTelemetry("Idle", turret.getLastEncoderVoltage(), turret.getAngleDegrees(), 0.0);
    }

    @Override
    public void start() {
        prevA = gamepad1.a;
        prevX = gamepad1.x;
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
        prevDpadLeft = gamepad1.dpad_left;
        prevDpadRight = gamepad1.dpad_right;
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean x = gamepad1.x;
        boolean dUp = gamepad1.dpad_up;
        boolean dDown = gamepad1.dpad_down;
        boolean dLeft = gamepad1.dpad_left;
        boolean dRight = gamepad1.dpad_right;
        double stick = -gamepad1.left_stick_x;

        String state;
        double voltage;
        double angle;
        double power;

        if (b) {
            holdTarget = false;
            if (wasHolding) {
                turret.stop();
                wasHolding = false;
            }
            turret.update(null);
            state = "Stopped";
            voltage = turret.getLastEncoderVoltage();
            angle = turret.getAngleDegrees();
            power = 0.0;
        } else if (x && !prevX) {
            holdTarget = false;
            wasHolding = false;
            boolean zeroed = turret.zero();
            velocity.reset();
            unwrappedAngle = Double.NaN;
            turret.stop();
            state = zeroed ? "Zeroed" : "Invalid encoder";
            voltage = turret.getLastEncoderVoltage();
            angle = turret.getAngleDegrees();
            power = 0.0;
        } else if (Math.abs(stick) > STICK_DEADBAND) {
            holdTarget = false;
            if (wasHolding) {
                turret.stop();
                wasHolding = false;
            }
            double limit = Double.isFinite(manualMaxPower)
                    ? Math.min(1.0, Math.abs(manualMaxPower)) : 0.0;
            angle = turret.sampleAngleDegrees();
            voltage = turret.getLastEncoderVoltage();
            power = Double.isFinite(angle) ? Range.clip(stick, -1.0, 1.0) * limit : 0.0;
            servo1.setPower(Turret.POLLEN.servo1Reversed ? -power : power);
            servo2.setPower(Turret.POLLEN.servo2Reversed ? -power : power);
            state = "Manual";
        } else {
            if (dUp && !prevDpadUp) {
                targetAngleDeg = 0.0;
                holdTarget = true;
            } else if (dLeft && !prevDpadLeft) {
                targetAngleDeg = 90.0;
                holdTarget = true;
            } else if (dRight && !prevDpadRight) {
                targetAngleDeg = -90.0;
                holdTarget = true;
            } else if (dDown && !prevDpadDown) {
                targetAngleDeg = 180.0;
                holdTarget = true;
            } else if (a && !prevA) {
                holdTarget = true;
            }

            if (holdTarget) {
                turret.holdAngle(targetAngleDeg);
                turret.update(null);
                wasHolding = true;
                state = turret.isAimed() ? "Aimed" : "Holding";
            } else {
                if (wasHolding) {
                    turret.stop();
                    wasHolding = false;
                }
                turret.update(null);
                state = "Idle";
            }
            voltage = turret.getLastEncoderVoltage();
            angle = turret.getAngleDegrees();
            power = turret.getCommandedPower();
        }

        prevA = a;
        prevX = x;
        prevDpadUp = dUp;
        prevDpadDown = dDown;
        prevDpadLeft = dLeft;
        prevDpadRight = dRight;

        showTelemetry(state, voltage, angle, power);
    }

    private void showTelemetry(String state, double voltage, double angle, double power) {
        unwrappedAngle = TurretTestBench.unwrapNextDegrees(unwrappedAngle, angle);
        velocity.update(System.nanoTime(), unwrappedAngle);
        telemetry.addLine("Direct PD | No sweep ramp");
        telemetry.addLine("Left stick: manual | D-pad: 0/90/-90/180 deg");
        telemetry.addLine("Cross/A: hold target | Square/X: zero | Circle/B: stop");
        telemetry.addData("State", Double.isFinite(angle) ? state : "Invalid encoder");
        telemetry.addData("Angle (deg)", Double.isFinite(angle) ? angle : 0.0);
        telemetry.addData("Target (deg)", Double.isFinite(targetAngleDeg) ? targetAngleDeg : 0.0);
        telemetry.addData("Error (deg)",
                holdTarget && Double.isFinite(turret.getErrorDegrees())
                        ? turret.getErrorDegrees() : 0.0);
        telemetry.addData("Power", Double.isFinite(power) ? power : 0.0);
        telemetry.addData("Encoder (V)", Double.isFinite(voltage) ? voltage : 0.0);
        telemetry.addData("Speed (deg/s)", velocity.getVelocityDegPerSec());
        telemetry.addData("Rejected samples", turret.getRejectedEncoderSamples());
        telemetry.addData("Home (V)",
                Double.isFinite(Turret.POLLEN.homeVoltage) ? Turret.POLLEN.homeVoltage : 0.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        holdTarget = false;
        if (turret != null) {
            turret.stop();
        }
    }
}
