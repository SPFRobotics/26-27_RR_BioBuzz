package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

/** Runs one bounded position step on the pollen turret using the match controller. */
@Config
@Utility(name = "Pollen Turret PID Tuner")
public final class
PollenTurretPIDTuner extends OpMode {
    private static final double MAX_TRIAL_POWER = 1.0;

    public static volatile double kP = Turret.POLLEN.kP;
    public static volatile double kD = Turret.POLLEN.kD;
    public static volatile double kS = Turret.POLLEN.kS;
    public static volatile double toleranceDeg = Turret.POLLEN.toleranceDegrees;
    public static volatile double maxPower = MAX_TRIAL_POWER;
    public static volatile double largeTurnRateDegPerSec = Turret.POLLEN.largeTurnRateDegPerSec;
    public static volatile double largeTurnKv = Turret.POLLEN.largeTurnKv;
    public static volatile double largeTurnPowerRate = Turret.POLLEN.largeTurnPowerRate;
    public static volatile double travelLimitDeg = 35.0;
    public static volatile double targetDeg = 10.0;
    public static volatile boolean encoderReversed = Turret.POLLEN.encoderReversed;
    public static volatile boolean servo1Reversed = Turret.POLLEN.servo1Reversed;
    public static volatile boolean servo2Reversed = Turret.POLLEN.servo2Reversed;
    // Increment to send a one-shot request from Dashboard.
    public static volatile int centerRequest;
    public static volatile int stepRequest;

    private static final long TRIAL_NANOS = 2_500_000_000L;
    private static final double TRAVEL_MARGIN_DEG = 5.0;
    private static final double MIN_STEP_DEG = 5.0;

    private final Turret.Params params = new Turret.Params("Pollen tuner", 0.0, 0.0);
    private final TurretTestBench.StepMetrics metrics = new TurretTestBench.StepMetrics();
    private final TurretTestBench.VelocityTracker velocity = new TurretTestBench.VelocityTracker();
    private AnalogInput encoder;
    private Turret turret;
    private double encoderVoltage;
    private double minInitVoltage = Double.POSITIVE_INFINITY;
    private double maxInitVoltage = Double.NEGATIVE_INFINITY;
    private int lastCenterRequest;
    private int lastStepRequest;
    private boolean centered;
    private boolean previousX;
    private boolean running;
    private long trialStart;
    private double angleDeg = Double.NaN;
    private double trialTargetDeg = Double.NaN;
    private double trialLimitDeg;
    private double startingErrorDeg;
    private String status = "Start, then capture the center of clear turret travel";

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        encoder = hardwareMap.get(AnalogInput.class, Turret.POLLEN_ENCODER_PORT);
        CRServo servo1 = hardwareMap.get(CRServo.class, "pollenTurret1");
        CRServo servo2 = hardwareMap.get(CRServo.class, "pollenTurret2");
        encoderVoltage = encoder.getVoltage();
        params.encoderMaxVoltage = Turret.POLLEN.encoderMaxVoltage;
        params.encoderMaxRateDegPerSec = Turret.POLLEN.encoderMaxRateDegPerSec;
        params.feedbackHysteresisDegrees = Turret.POLLEN.feedbackHysteresisDegrees;
        turret = new Turret(params, Alliance.UNKNOWN, () -> encoderVoltage,
                servo1::setPower, servo2::setPower, System::nanoTime);
    }

    @Override
    public void init_loop() {
        encoderVoltage = encoder.getVoltage();
        if (Double.isFinite(encoderVoltage)) {
            minInitVoltage = Math.min(minInitVoltage, encoderVoltage);
            maxInitVoltage = Math.max(maxInitVoltage, encoderVoltage);
        }
        telemetry.addLine("Encoder sweep in INIT. Servo commands are zero.");
        telemetry.addData("encoderVoltage", encoderVoltage);
        if (minInitVoltage <= maxInitVoltage) {
            telemetry.addData("minInitVoltage", minInitVoltage);
            telemetry.addData("maxInitVoltage", maxInitVoltage);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        lastCenterRequest = centerRequest;
        lastStepRequest = stepRequest;
        previousX = gamepad1.x;
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        encoderVoltage = encoder.getVoltage();
        double wrappedDeg = turret.sampleAngleDegrees();
        angleDeg = centered ? TurretTestBench.unwrapNextDegrees(angleDeg, wrappedDeg) : Double.NaN;
        velocity.update(now, angleDeg);

        boolean x = gamepad1.x;
        int centerCommand = centerRequest;
        int stepCommand = stepRequest;
        boolean capture = centerCommand != lastCenterRequest || (x && !previousX);
        boolean step = stepCommand != lastStepRequest;
        previousX = x;
        lastCenterRequest = centerCommand;
        lastStepRequest = stepCommand;

        if (!Double.isFinite(wrappedDeg)) {
            centered = false;
            endTrial("Invalid encoder reading. Capture center again after checking the encoder");
        } else if (gamepad1.b) {
            endTrial("Stopped by Gamepad 1");
        } else if (capture && !running) {
            captureTravelCenter(now);
        } else if (running) {
            updateTrial(now);
        } else if (step) {
            startTrial(now);
        }

        telemetry.addLine("X or increment centerRequest to capture center. Set targetDeg, then increment stepRequest. B stops.");
        telemetry.addData("Status", status);
        if (Double.isFinite(angleDeg)) telemetry.addData("angleDeg", angleDeg);
        if (Double.isFinite(trialTargetDeg)) {
            telemetry.addData("targetDeg", trialTargetDeg);
            if (Double.isFinite(angleDeg)) telemetry.addData("errorDeg", trialTargetDeg - angleDeg);
            telemetry.addData("Trial gains", "kP=%.6f kD=%.6f kS=%.6f cap=%.3f ramp=%.1f deg/s sweep kV=%.6f",
                    params.kP, params.kD, params.kS, params.maxPower,
                    params.largeTurnRateDegPerSec, params.largeTurnKv);
        }
        telemetry.addData("velocityDegPerSec", velocity.getVelocityDegPerSec());
        telemetry.addData("power", turret.getCommandedPower());
        telemetry.addData("encoderVoltage", encoderVoltage);
        telemetry.addData("rejectedEncoderSamples", turret.getRejectedEncoderSamples());
        telemetry.addData("Step metrics", metrics.summary(trialTargetDeg - angleDeg));
        telemetry.update();
    }

    private void captureTravelCenter(long now) {
        params.encoderReversed = encoderReversed;
        centered = turret.zero();
        angleDeg = centered ? 0.0 : Double.NaN;
        trialTargetDeg = Double.NaN;
        metrics.reset();
        velocity.reset();
        velocity.update(now, angleDeg);
        status = centered ? "Center captured" : "Invalid encoder reading";
    }

    private void startTrial(long now) {
        if (!centered || params.encoderReversed != encoderReversed) {
            status = "Capture center before starting a step";
            return;
        }

        double limit = travelLimitDeg;
        double target = targetDeg;
        double p = kP;
        double d = kD;
        double friction = kS;
        double tolerance = toleranceDeg;
        double powerCap = maxPower;
        double largeTurnRate = largeTurnRateDegPerSec;
        double sweepKv = largeTurnKv;
        double sweepPowerRate = largeTurnPowerRate;
        if (!(limit > TRAVEL_MARGIN_DEG && limit <= 90.0
                && Math.abs(angleDeg) < limit
                && Math.abs(target) <= limit - TRAVEL_MARGIN_DEG
                && Math.abs(target - angleDeg) >= MIN_STEP_DEG)) {
            status = "Choose a step of at least 5 deg with the target at least 5 deg inside the travel limit";
            return;
        }
        if (!(Double.isFinite(p) && p >= 0.0 && Double.isFinite(d) && d >= 0.0
                && friction >= 0.0 && friction <= 1.0 && tolerance > 0.0 && tolerance < MIN_STEP_DEG
                && powerCap > 0.0 && powerCap <= MAX_TRIAL_POWER
                && Double.isFinite(largeTurnRate) && largeTurnRate >= 0.0
                && Double.isFinite(sweepKv) && sweepKv >= 0.0
                && Double.isFinite(sweepPowerRate) && sweepPowerRate >= 0.0)) {
            status = "Check gains, tolerance, power cap (0 < cap <= 1.0), and large-turn settings";
            return;
        }

        params.kP = p;
        params.kD = d;
        params.kS = friction;
        params.toleranceDegrees = tolerance;
        params.maxPower = powerCap;
        params.largeTurnRateDegPerSec = largeTurnRate;
        params.largeTurnKv = sweepKv;
        params.largeTurnPowerRate = sweepPowerRate;
        params.servo1Reversed = servo1Reversed;
        params.servo2Reversed = servo2Reversed;
        trialTargetDeg = target;
        trialLimitDeg = limit;
        startingErrorDeg = Math.abs(target - angleDeg);
        trialStart = now;
        metrics.start(now, angleDeg, target);
        turret.holdAngle(target);
        running = true;
        status = "Running step";
        updateTrial(now);
    }

    private void updateTrial(long now) {
        metrics.update(now, angleDeg, trialTargetDeg, params.toleranceDegrees);
        if (Math.abs(angleDeg) >= trialLimitDeg) {
            endTrial("Travel limit reached. Check clearance and recenter before retrying");
            centered = false;
        } else if (Math.abs(trialTargetDeg - angleDeg) > startingErrorDeg + TRAVEL_MARGIN_DEG) {
            endTrial("Turret moved away from the target. Check servo and encoder directions");
        } else if (now - trialStart >= TRIAL_NANOS) {
            endTrial(metrics.isSettled() ? "Step complete" : "Step ended before settling");
        } else {
            turret.updateWithSampledAngle(null);
        }
    }

    private void endTrial(String message) {
        turret.stop();
        running = false;
        status = message;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
