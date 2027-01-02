package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelPollen;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

/** Basic Dashboard-only PID tuner for the pollen turret. */
@Config
@Utility(name = "Basic Pollen Turret Tuner")
public class BasicPollenTurretTuner extends OpMode {
    public static volatile boolean enabled = false;
    public static volatile double targetDeg = 0.0;
    public static volatile double kP = Turret.POLLEN.kP;
    public static volatile double kD = Turret.POLLEN.kD;
    public static volatile double kS = Turret.POLLEN.kS;
    public static volatile double toleranceDeg = Turret.POLLEN.toleranceDegrees;
    public static volatile double maxPower = Turret.POLLEN.maxPower;
    public static volatile double maxPowerAccelPerSec = Turret.POLLEN.maxPowerAccelPerSec;
    // Toggle in Dashboard to capture the current angle as 0 deg (also stops the turret).
    public static volatile boolean zeroToggle = false;

    private final Turret.Params params = new Turret.Params("Pollen tuner", 0.0, 0.0);
    private Turret turret;
    private FlywheelPollen flywheel;
    private boolean lastZeroToggle;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        enabled = false;
        lastZeroToggle = zeroToggle;
        flywheel = new FlywheelPollen(hardwareMap);
        params.homeVoltage = Turret.POLLEN.homeVoltage;
        params.encoderMaxVoltage = Turret.POLLEN.encoderMaxVoltage;
        params.encoderMaxRateDegPerSec = Turret.POLLEN.encoderMaxRateDegPerSec;
        params.homeAngleDegrees = Turret.POLLEN.homeAngleDegrees;
        params.encoderReversed = Turret.POLLEN.encoderReversed;
        params.servo1Reversed = Turret.POLLEN.servo1Reversed;
        params.servo2Reversed = Turret.POLLEN.servo2Reversed;
        params.feedbackHysteresisDegrees = Turret.POLLEN.feedbackHysteresisDegrees;
        params.maxPowerAccelPerSec = Turret.POLLEN.maxPowerAccelPerSec;

        turret = new Turret(
                hardwareMap,
                params,
                "pollenTurret1",
                "pollenTurret2",
                Turret.POLLEN_ENCODER_PORT,
                Alliance.UNKNOWN);
    }

    @Override
    public void init_loop() {
        String status;
        if (consumeZeroToggle()) {
            status = turret.zero() ? "Init (zeroed)" : "Invalid encoder";
        } else {
            turret.update(null);
            status = Double.isFinite(turret.getAngleDegrees()) ? "Init (idle)" : "Invalid encoder";
        }
        sendTelemetry(status, targetDeg);
    }

    @Override
    public void loop() {
        flywheel.runAtRPM(3000);
        flywheel.update();

        double target = targetDeg;
        double p = kP;
        double d = kD;
        double s = kS;
        double tol = toleranceDeg;
        double cap = maxPower;
        double accel = maxPowerAccelPerSec;
        boolean valid = Double.isFinite(target)
                && Double.isFinite(p) && p >= 0.0
                && Double.isFinite(d) && d >= 0.0
                && Double.isFinite(s) && s >= 0.0 && s <= 1.0
                && Double.isFinite(tol) && tol >= 0.0
                && Double.isFinite(cap) && cap > 0.0 && cap <= 1.0
                && Double.isFinite(accel) && accel >= 0.0;

        String status;
        if (consumeZeroToggle()) {
            enabled = false;
            turret.stop();
            status = turret.zero() ? "Zeroed (idle)" : "Invalid encoder";
        } else if (!valid) {
            enabled = false;
            turret.stop();
            turret.update(null);
            status = "Invalid settings";
        } else if (enabled) {
            params.kP = p;
            params.kD = d;
            params.kS = s;
            params.toleranceDegrees = tol;
            params.maxPower = cap;
            params.maxPowerAccelPerSec = accel;
            turret.holdAngle(target);
            turret.update(null);
            status = !Double.isFinite(turret.getAngleDegrees()) ? "Invalid encoder"
                    : turret.isAimed() ? "Aimed" : "Turning";
        } else {
            turret.stop();
            turret.update(null);
            status = Double.isFinite(turret.getAngleDegrees()) ? "Idle" : "Invalid encoder";
        }

        sendTelemetry(status, target);
    }

    private boolean consumeZeroToggle() {
        boolean current = zeroToggle;
        boolean changed = current != lastZeroToggle;
        lastZeroToggle = current;
        return changed;
    }

    private void sendTelemetry(String status, double rawTarget) {
        double angle = turret.getAngleDegrees();
        double target = Double.isFinite(rawTarget) ? Turret.wrapDegrees(rawTarget) : 0.0;
        double error = Double.isFinite(angle) ? Turret.wrapDegrees(target - angle) : 0.0;
        double voltage = turret.getLastEncoderVoltage();

        telemetry.addLine("START runs the flywheel | enabled controls the turret | zeroToggle zeros the turret");
        telemetry.addData("status", status);
        telemetry.addData("enabled", enabled);
        telemetry.addData("angleDeg", Double.isFinite(angle) ? angle : 0.0);
        telemetry.addData("targetDeg", target);
        telemetry.addData("errorDeg", error);
        telemetry.addData("power", turret.getCommandedPower());
        telemetry.addData("encoderVoltage", Double.isFinite(voltage) ? voltage : 0.0);
        telemetry.addData("homeVoltage", params.homeVoltage);
        telemetry.addData("isAimed", turret.isAimed());
        telemetry.addData("Flywheel RPM", flywheel.getRPM());
        telemetry.addData("Flywheel target RPM", flywheel.getTargetRPM());
        telemetry.update();
    }

    @Override
    public void stop() {
        enabled = false;
        if (flywheel != null) {
            flywheel.stop();
        }
        if (turret != null) {
            turret.stop();
        }
    }
}
