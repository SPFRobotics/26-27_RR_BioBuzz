package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

/** Basic Dashboard-only PID tuner for the nectar turret. */
@Config
@Utility(name = "Basic Nectar Turret Tuner")
public class BasicNectarTurretTuner extends OpMode {
    public static volatile boolean enabled = false;
    public static volatile double targetDeg = 0.0;
    public static volatile double kP = Turret.NECTAR.kP;
    public static volatile double kD = Turret.NECTAR.kD;
    public static volatile double kS = Turret.NECTAR.kS;
    public static volatile double toleranceDeg = Turret.NECTAR.toleranceDegrees;
    public static volatile double maxPower = Turret.NECTAR.maxPower;
    public static volatile double maxPowerAccelPerSec = Turret.NECTAR.maxPowerAccelPerSec;
    public static volatile double encoderMaxVoltage = Turret.NECTAR.encoderMaxVoltage;
    public static volatile boolean encoderReversed = Turret.NECTAR.encoderReversed;
    public static volatile boolean servo1Reversed = Turret.NECTAR.servo1Reversed;
    public static volatile boolean servo2Reversed = Turret.NECTAR.servo2Reversed;
    // Toggle in Dashboard to capture the current angle as 0 deg (also stops the turret).
    public static volatile boolean zeroToggle = false;

    private final Turret.Params params = new Turret.Params("Nectar tuner", 0.0, 0.0);
    private Turret turret;
    private FlywheelNectar flywheel;
    private boolean lastZeroToggle;
    private double minInitVoltage = Double.POSITIVE_INFINITY;
    private double maxInitVoltage = Double.NEGATIVE_INFINITY;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        enabled = false;
        lastZeroToggle = zeroToggle;
        minInitVoltage = Double.POSITIVE_INFINITY;
        maxInitVoltage = Double.NEGATIVE_INFINITY;
        flywheel = new FlywheelNectar(hardwareMap);

        params.homeVoltage = Turret.NECTAR.homeVoltage;
        params.encoderMaxVoltage = Turret.NECTAR.encoderMaxVoltage;
        params.encoderMaxRateDegPerSec = Turret.NECTAR.encoderMaxRateDegPerSec;
        params.homeAngleDegrees = Turret.NECTAR.homeAngleDegrees;
        params.encoderReversed = Turret.NECTAR.encoderReversed;
        params.servo1Reversed = Turret.NECTAR.servo1Reversed;
        params.servo2Reversed = Turret.NECTAR.servo2Reversed;
        params.feedbackHysteresisDegrees = Turret.NECTAR.feedbackHysteresisDegrees;
        params.maxPowerAccelPerSec = Turret.NECTAR.maxPowerAccelPerSec;

        turret = new Turret(
                hardwareMap,
                params,
                "nectarTurret1",
                "nectarTurret2",
                Turret.NECTAR_ENCODER_PORT,
                Alliance.UNKNOWN);
    }

    @Override
    public void init_loop() {
        double encMaxV = encoderMaxVoltage;
        if (Double.isFinite(encMaxV) && encMaxV > 0.0) {
            params.encoderMaxVoltage = encMaxV;
        }
        params.encoderReversed = encoderReversed;

        String status;
        if (consumeZeroToggle()) {
            status = turret.zero() ? "Init (zeroed)" : "Invalid encoder";
        } else {
            turret.update(null);
            status = Double.isFinite(turret.getAngleDegrees()) ? "Init (idle)" : "Invalid encoder";
        }
        double voltage = turret.getLastEncoderVoltage();
        if (Double.isFinite(voltage)) {
            minInitVoltage = Math.min(minInitVoltage, voltage);
            maxInitVoltage = Math.max(maxInitVoltage, voltage);
        }
        sendTelemetry(status, targetDeg, true);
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
        double encMaxV = encoderMaxVoltage;
        boolean encRev = encoderReversed;
        boolean s1Rev = servo1Reversed;
        boolean s2Rev = servo2Reversed;

        boolean valid = Double.isFinite(target)
                && Double.isFinite(p) && p >= 0.0
                && Double.isFinite(d) && d >= 0.0
                && Double.isFinite(s) && s >= 0.0 && s <= 1.0
                && Double.isFinite(tol) && tol >= 0.0
                && Double.isFinite(cap) && cap > 0.0 && cap <= 1.0
                && Double.isFinite(accel) && accel >= 0.0
                && Double.isFinite(encMaxV) && encMaxV > 0.0;

        String status;
        if (consumeZeroToggle()) {
            enabled = false;
            turret.stop();
            if (Double.isFinite(encMaxV) && encMaxV > 0.0) {
                params.encoderMaxVoltage = encMaxV;
            }
            params.encoderReversed = encRev;
            status = turret.zero() ? "Zeroed (idle)" : "Invalid encoder";
        } else if (!valid) {
            enabled = false;
            turret.stop();
            turret.update(null);
            status = "Invalid settings";
        } else if (enabled) {
            boolean encoderConfigChanged = params.encoderReversed != encRev
                    || Double.compare(params.encoderMaxVoltage, encMaxV) != 0;
            params.kP = p;
            params.kD = d;
            params.kS = s;
            params.toleranceDegrees = tol;
            params.maxPower = cap;
            params.maxPowerAccelPerSec = accel;
            params.encoderMaxVoltage = encMaxV;
            params.encoderReversed = encRev;
            params.servo1Reversed = s1Rev;
            params.servo2Reversed = s2Rev;
            if (encoderConfigChanged) {
                turret.stop();
            }
            turret.holdAngle(target);
            turret.update(null);
            status = !Double.isFinite(turret.getAngleDegrees()) ? "Invalid encoder"
                    : turret.isAimed() ? "Aimed" : "Turning";
        } else {
            params.encoderMaxVoltage = encMaxV;
            params.encoderReversed = encRev;
            params.servo1Reversed = s1Rev;
            params.servo2Reversed = s2Rev;
            turret.stop();
            turret.update(null);
            status = Double.isFinite(turret.getAngleDegrees()) ? "Idle" : "Invalid encoder";
        }

        sendTelemetry(status, target, false);
    }

    private boolean consumeZeroToggle() {
        boolean current = zeroToggle;
        boolean changed = current != lastZeroToggle;
        lastZeroToggle = current;
        return changed;
    }

    private void sendTelemetry(String status, double rawTarget, boolean inInit) {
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
        if (inInit && minInitVoltage <= maxInitVoltage) {
            telemetry.addData("minInitVoltage", minInitVoltage);
            telemetry.addData("maxInitVoltage", maxInitVoltage);
        }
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
