package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Standalone or on-robot test bench for bringing up and tuning {@link Turret}
 * (homeVoltage, encoder sign, individual CRServo directions, kS, kV, kP, kD, tolerance,
 * and simulated hive tracking) via FTC Dashboard and Gamepad 1.
 */
@Config
@Utility(name = "Turret Test Bench")
public class TurretTestBench extends OpMode {
    public enum TurretProfile { NECTAR, POLLEN }

    public enum BenchMode {
        IDLE,
        SERVO1_ONLY,
        SERVO2_ONLY,
        MANUAL_BOTH,
        KS_RAMP,
        HOLD_ANGLE,
        AUTO_STEP,
        VIRTUAL_TRACK
    }

    public enum VirtualMotion { SINE_WAVE, CONSTANT_SPIN }

    // --- Hardware selection (applied during init) ---
    public static TurretProfile turretProfile = TurretProfile.NECTAR;
    // Leave blank to use the selected profile's robot names.
    public static String servo1NameOverride = "";
    public static String servo2NameOverride = "";
    public static String encoderPortOverride = "";
    // Set true on a 1-servo prototype bench if servo 2 is not connected yet.
    public static boolean singleServoBench = false;

    // --- Active mode (live-editable in FTC Dashboard or via Gamepad 1 LB/RB) ---
    public static BenchMode mode = BenchMode.IDLE;
    public static boolean freewheelInIdle = true;

    // --- Safety limits ---
    // Start low (0.35) until encoder and servo signs are verified, then raise to 1.0.
    public static double benchMaxPower = 0.35;
    // Optional travel clamp in degrees from zero if bench cables cannot spin freely; 0 = unlimited.
    public static double softLimitDegrees = 0.0;
    // Trips to IDLE if turret moves opposite to commanded power in closed-loop.
    public static boolean runawayProtection = true;

    // --- Open-loop & kS ramp ---
    public static double openLoopPower = 0.0;
    public static double ksRampRatePerSec = 0.05;
    public static boolean ksRampReverse = false;

    // --- Closed-loop HOLD_ANGLE & AUTO_STEP ---
    public static double targetAngleDeg = 0.0;
    public static double stepAngleADeg = 0.0;
    public static double stepAngleBDeg = 90.0;
    public static double stepPeriodSec = 2.0;

    // --- VIRTUAL_TRACK (for tuning kV without a drivetrain) ---
    public static VirtualMotion virtualMotion = VirtualMotion.SINE_WAVE;
    public static double virtualSineAmplitudeDeg = 60.0;
    public static double virtualSineFreqHz = 0.25;
    public static double virtualSpinDegPerSec = 60.0;

    private static final double STICK_DEADBAND = 0.08;
    private static final double KS_BREAKAWAY_DEGREES = 2.0;
    private static final double KS_BREAKAWAY_FALLBACK_DEGREES = 5.0;
    private static final double KS_BREAKAWAY_SPEED_DEG_PER_SEC = 10.0;
    private static final double MIN_STEP_PERIOD_SEC = 0.25;
    private static final double VIRTUAL_TRACK_WARMUP_SEC = 1.0;

    private TurretProfile activeProfile;
    private Turret.Params params;
    private String servo1Name;
    private String servo2Name;
    private String encoderPortName;

    private AnalogInput encoder;
    private CRServo servo1;
    private CRServo servo2;
    private Turret turret;

    private double lastRawVoltage = Double.NaN;
    private double unwrappedDeg = Double.NaN;
    private double wrappedDeg = Double.NaN;
    private double lastAppliedPower;
    private double lastTurretCommandPower;
    private boolean softLimitClamped;
    private double loopMs;
    private long lastLoopNanos;

    private BenchMode activeMode = BenchMode.IDLE;
    private boolean lastFreewheelInIdle = true;
    private boolean lastEncoderReversed;
    private double lastHomeVoltage;
    private double lastHomeAngleDegrees;
    private double lastEncoderMaxVoltage;

    private final VelocityTracker velocityTracker = new VelocityTracker();
    private final StepMetrics stepMetrics = new StepMetrics();
    private final FeedforwardFit ffFit = new FeedforwardFit();
    private final RunawayGuard runawayGuard = new RunawayGuard();
    private final TrackingStats trackingStats = new TrackingStats();

    // Mode state
    private double lastHoldTargetDeg = Double.NaN;
    private boolean stepOnB;
    private double activeStepTargetDeg;
    private long stepPhaseStartNanos;
    private long ksRampStartNanos;
    private double ksRampStartDeg;
    private double lastMeasuredKs = Double.NaN;
    private String ksRampStatus = "Not run";
    private long virtualStartNanos;
    private double lastVirtualHeadingDeg;
    private VirtualMotion lastVirtualMotion;
    private double lastTrackKp;
    private double lastTrackKd;
    private double lastTrackKs;
    private double lastTrackKv;
    private String safetyTripReason;

    // Gamepad edge latches
    private boolean prevB;
    private boolean prevX;
    private boolean prevY;
    private boolean prevA;
    private boolean prevLb;
    private boolean prevRb;
    private boolean prevDpadUp;
    private boolean prevDpadDown;
    private boolean prevDpadLeft;
    private boolean prevDpadRight;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Always start in a safe, unpowered state on fresh init.
        mode = BenchMode.IDLE;
        openLoopPower = 0.0;
        safetyTripReason = null;
        ksRampStatus = "Not run";
        lastMeasuredKs = Double.NaN;

        activeProfile = turretProfile != null ? turretProfile : TurretProfile.NECTAR;
        params = activeProfile == TurretProfile.POLLEN ? Turret.POLLEN : Turret.NECTAR;
        servo1Name = resolveName(servo1NameOverride,
                activeProfile == TurretProfile.POLLEN ? "pollenTurret1" : "nectarTurret1");
        servo2Name = resolveName(servo2NameOverride,
                activeProfile == TurretProfile.POLLEN ? "pollenTurret2" : "nectarTurret2");
        encoderPortName = resolveName(encoderPortOverride,
                activeProfile == TurretProfile.POLLEN
                        ? Turret.POLLEN_ENCODER_PORT : Turret.NECTAR_ENCODER_PORT);

        encoder = hardwareMap.get(AnalogInput.class, encoderPortName);
        servo1 = hardwareMap.get(CRServo.class, servo1Name);
        if (singleServoBench) {
            servo2 = null;
        } else {
            servo2 = hardwareMap.tryGet(CRServo.class, servo2Name);
            if (servo2 == null) {
                throw new IllegalArgumentException(
                        "Servo 2 '" + servo2Name + "' not found. Configure it or set "
                                + "TurretTestBench.singleServoBench = true.");
            }
        }

        lastRawVoltage = encoder.getVoltage();
        lastEncoderReversed = params.encoderReversed;
        lastHomeVoltage = params.homeVoltage;
        lastHomeAngleDegrees = params.homeAngleDegrees;
        lastEncoderMaxVoltage = params.encoderMaxVoltage;
        updateAngleFromVoltage(true);

        turret = new Turret(
                params,
                Alliance.BLUE,
                () -> lastRawVoltage,
                this::acceptTurretServo1,
                this::acceptTurretServo2,
                System::nanoTime);

        long now = System.nanoTime();
        lastLoopNanos = now;
        velocityTracker.reset();
        velocityTracker.update(now, unwrappedDeg);
        enterMode(BenchMode.IDLE, now);
        emitTelemetry(now);
    }

    @Override
    public void init_loop() {
        long now = System.nanoTime();
        sampleSensors(now);
        applyIdleOutputs();
        emitTelemetry(now);
    }

    @Override
    public void start() {
        long now = System.nanoTime();
        lastLoopNanos = now;
        latchGamepadState();
        BenchMode requested = mode != null ? mode : BenchMode.IDLE;
        enterMode(requested, now);
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        sampleSensors(now);
        handleGamepad(now);

        BenchMode requestedMode = mode != null ? mode : BenchMode.IDLE;
        if (requestedMode != activeMode) {
            enterMode(requestedMode, now);
        }

        softLimitClamped = false;
        lastTurretCommandPower = 0.0;

        switch (activeMode) {
            case IDLE:
                if (freewheelInIdle != lastFreewheelInIdle) {
                    applyIdleOutputs();
                }
                break;
            case SERVO1_ONLY:
                runSingleServo(true);
                break;
            case SERVO2_ONLY:
                runSingleServo(false);
                break;
            case MANUAL_BOTH:
                runManualBoth(now);
                break;
            case KS_RAMP:
                runKsRamp(now);
                break;
            case HOLD_ANGLE:
                runHoldAngle(now);
                break;
            case AUTO_STEP:
                runAutoStep(now);
                break;
            case VIRTUAL_TRACK:
                runVirtualTrack(now);
                break;
        }

        emitTelemetry(now);
    }

    @Override
    public void stop() {
        mode = BenchMode.IDLE;
        openLoopPower = 0.0;
        activeMode = BenchMode.IDLE;
        if (turret != null) {
            turret.stop();
        }
        if (servo1 != null) {
            setPwmEnabled(servo1, true);
            servo1.setPower(0.0);
        }
        if (servo2 != null) {
            setPwmEnabled(servo2, true);
            servo2.setPower(0.0);
        }
        lastAppliedPower = 0.0;
    }

    private void sampleSensors(long now) {
        if (lastLoopNanos != 0L && now > lastLoopNanos) {
            loopMs = (now - lastLoopNanos) * 1e-6;
        }
        lastLoopNanos = now;

        // Read the analog input once per loop so AUTO bulk caching does not issue a duplicate read.
        lastRawVoltage = encoder.getVoltage();

        boolean encoderConfigChanged = params.encoderReversed != lastEncoderReversed
                || Double.compare(params.homeVoltage, lastHomeVoltage) != 0
                || Double.compare(params.homeAngleDegrees, lastHomeAngleDegrees) != 0
                || Double.compare(params.encoderMaxVoltage, lastEncoderMaxVoltage) != 0;
        if (encoderConfigChanged) {
            lastEncoderReversed = params.encoderReversed;
            lastHomeVoltage = params.homeVoltage;
            lastHomeAngleDegrees = params.homeAngleDegrees;
            lastEncoderMaxVoltage = params.encoderMaxVoltage;
            velocityTracker.reset();
            runawayGuard.reset();
            stepMetrics.reset();
            ffFit.reset();
            trackingStats.reset();
        }

        updateAngleFromVoltage(encoderConfigChanged);
        velocityTracker.update(now, unwrappedDeg);
    }

    private void updateAngleFromVoltage(boolean resetUnwrap) {
        wrappedDeg = turret == null ? Turret.voltageToAngleDegrees(lastRawVoltage, params)
                : turret.sampleAngleDegrees();
        if (!Double.isFinite(wrappedDeg)) {
            unwrappedDeg = Double.NaN;
        } else if (resetUnwrap || !Double.isFinite(unwrappedDeg)) {
            unwrappedDeg = wrappedDeg;
        } else {
            unwrappedDeg = unwrapNextDegrees(unwrappedDeg, wrappedDeg);
        }
    }

    private void zeroEncoder(long now) {
        if (!turret.zero()) {
            safetyTripReason = String.format(
                    "ZERO FAILED: analog voltage %.3f V outside [0, %.3f] V",
                    lastRawVoltage, params.encoderMaxVoltage);
            return;
        }
        lastHomeVoltage = params.homeVoltage;
        lastHomeAngleDegrees = params.homeAngleDegrees;
        updateAngleFromVoltage(true);
        velocityTracker.reset();
        velocityTracker.update(now, unwrappedDeg);
        stepMetrics.reset();
        runawayGuard.reset();
        trackingStats.reset();
    }

    private void handleGamepad(long now) {
        boolean b = gamepad1.b;
        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean a = gamepad1.a;
        boolean lb = gamepad1.left_bumper;
        boolean rb = gamepad1.right_bumper;
        boolean dUp = gamepad1.dpad_up;
        boolean dDown = gamepad1.dpad_down;
        boolean dLeft = gamepad1.dpad_left;
        boolean dRight = gamepad1.dpad_right;

        // B / Circle: immediate stop to IDLE from any mode.
        if (b && !prevB) {
            openLoopPower = 0.0;
            mode = BenchMode.IDLE;
        }
        // X / Square: zero the encoder at physical home.
        if (x && !prevX) {
            zeroEncoder(now);
        }
        // LB / RB: cycle bench modes.
        if (lb && !prevLb) {
            mode = cycleMode(mode, -1);
        } else if (rb && !prevRb) {
            mode = cycleMode(mode, 1);
        }

        BenchMode current = mode != null ? mode : BenchMode.IDLE;
        if (current == BenchMode.SERVO1_ONLY || current == BenchMode.SERVO2_ONLY
                || current == BenchMode.MANUAL_BOTH) {
            if (dUp && !prevDpadUp) openLoopPower = bumpOpenLoop(openLoopPower, 0.02);
            if (dDown && !prevDpadDown) openLoopPower = bumpOpenLoop(openLoopPower, -0.02);
            if (dLeft && !prevDpadLeft) openLoopPower = bumpOpenLoop(openLoopPower, 0.005);
            if (dRight && !prevDpadRight) openLoopPower = bumpOpenLoop(openLoopPower, -0.005);
            if (y && !prevY) {
                openLoopPower = 0.0;
                ffFit.reset();
            }
        } else if (current == BenchMode.HOLD_ANGLE) {
            if (dUp && !prevDpadUp) targetAngleDeg = 0.0;
            if (dLeft && !prevDpadLeft) targetAngleDeg = 90.0;
            if (dRight && !prevDpadRight) targetAngleDeg = -90.0;
            if (dDown && !prevDpadDown) targetAngleDeg = 180.0;
            if (a && !prevA) targetAngleDeg = Turret.wrapDegrees(targetAngleDeg + 45.0);
            if (y && !prevY) targetAngleDeg = Turret.wrapDegrees(targetAngleDeg - 45.0);
        } else if (current == BenchMode.VIRTUAL_TRACK) {
            if (y && !prevY) {
                trackingStats.reset();
            }
        }

        prevB = b;
        prevX = x;
        prevY = y;
        prevA = a;
        prevLb = lb;
        prevRb = rb;
        prevDpadUp = dUp;
        prevDpadDown = dDown;
        prevDpadLeft = dLeft;
        prevDpadRight = dRight;
    }

    private void latchGamepadState() {
        prevB = gamepad1.b;
        prevX = gamepad1.x;
        prevY = gamepad1.y;
        prevA = gamepad1.a;
        prevLb = gamepad1.left_bumper;
        prevRb = gamepad1.right_bumper;
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
        prevDpadLeft = gamepad1.dpad_left;
        prevDpadRight = gamepad1.dpad_right;
    }

    private void enterMode(BenchMode nextMode, long now) {
        activeMode = nextMode;
        if (nextMode != BenchMode.IDLE) {
            safetyTripReason = null;
        }
        turret.stop();
        lastAppliedPower = 0.0;
        lastTurretCommandPower = 0.0;
        softLimitClamped = false;
        runawayGuard.reset();
        stepMetrics.reset();
        lastHoldTargetDeg = Double.NaN;

        switch (nextMode) {
            case IDLE:
                applyIdleOutputs();
                break;
            case SERVO1_ONLY:
                setPwmEnabled(servo1, true);
                servo1.setPower(0.0);
                if (servo2 != null) {
                    servo2.setPower(0.0);
                    setPwmEnabled(servo2, false);
                }
                break;
            case SERVO2_ONLY:
                servo1.setPower(0.0);
                setPwmEnabled(servo1, false);
                if (servo2 != null) {
                    setPwmEnabled(servo2, true);
                    servo2.setPower(0.0);
                }
                break;
            case MANUAL_BOTH:
                enableActiveServos();
                writeBothServos(0.0);
                ffFit.resetStability();
                break;
            case KS_RAMP:
                enableActiveServos();
                writeBothServos(0.0);
                ksRampStartNanos = now;
                ksRampStartDeg = unwrappedDeg;
                ksRampStatus = "Ramping...";
                break;
            case HOLD_ANGLE:
                enableActiveServos();
                if (Double.isFinite(targetAngleDeg)) {
                    lastHoldTargetDeg = targetAngleDeg;
                    turret.holdAngle(targetAngleDeg);
                    stepMetrics.start(now, wrappedDeg, targetAngleDeg);
                }
                break;
            case AUTO_STEP:
                enableActiveServos();
                double distA = Math.abs(Turret.wrapDegrees(stepAngleADeg - wrappedDeg));
                double distB = Math.abs(Turret.wrapDegrees(stepAngleBDeg - wrappedDeg));
                stepOnB = distB >= distA;
                activeStepTargetDeg = stepOnB ? stepAngleBDeg : stepAngleADeg;
                stepPhaseStartNanos = now;
                if (Double.isFinite(activeStepTargetDeg)) {
                    turret.holdAngle(activeStepTargetDeg);
                    stepMetrics.start(now, wrappedDeg, activeStepTargetDeg);
                }
                break;
            case VIRTUAL_TRACK:
                enableActiveServos();
                virtualStartNanos = now;
                lastVirtualMotion = virtualMotion != null ? virtualMotion : VirtualMotion.SINE_WAVE;
                latchTrackGains();
                trackingStats.reset();
                turret.trackHive(Turret.Cell.FAR);
                break;
        }
    }

    private void applyIdleOutputs() {
        lastFreewheelInIdle = freewheelInIdle;
        lastAppliedPower = 0.0;
        if (servo1 != null) {
            servo1.setPower(0.0);
            setPwmEnabled(servo1, !freewheelInIdle);
        }
        if (servo2 != null) {
            servo2.setPower(0.0);
            setPwmEnabled(servo2, !freewheelInIdle);
        }
    }

    private void enableActiveServos() {
        if (servo1 != null) setPwmEnabled(servo1, true);
        if (servo2 != null) setPwmEnabled(servo2, true);
    }

    private void runSingleServo(boolean useServo1) {
        if (!useServo1 && servo2 == null) {
            lastAppliedPower = 0.0;
            return;
        }
        double requested = readOpenLoopCommand();
        double safe = clampLogicalPower(requested);
        if (useServo1) {
            setPwmEnabled(servo1, true);
            servo1.setPower(params.servo1Reversed ? -safe : safe);
            if (servo2 != null) setPwmEnabled(servo2, false);
        } else {
            setPwmEnabled(servo1, false);
            setPwmEnabled(servo2, true);
            servo2.setPower(params.servo2Reversed ? -safe : safe);
        }
        lastAppliedPower = safe;
    }

    private void runManualBoth(long now) {
        double requested = readOpenLoopCommand();
        double safe = clampLogicalPower(requested);
        writeBothServos(safe);
        ffFit.update(now, safe, velocityTracker.getVelocityDegPerSec());
    }

    private void runKsRamp(long now) {
        if (!Double.isFinite(unwrappedDeg) || !Double.isFinite(ksRampStartDeg)) {
            ksRampStatus = "Stopped: invalid analog encoder voltage";
            mode = BenchMode.IDLE;
            enterMode(BenchMode.IDLE, now);
            return;
        }
        double rate = Double.isFinite(ksRampRatePerSec) && ksRampRatePerSec > 0.0
                ? ksRampRatePerSec : 0.05;
        double elapsedSec = Math.max(0.0, (now - ksRampStartNanos) * 1e-9);
        double requested = (ksRampReverse ? -1.0 : 1.0) * rate * elapsedSec;
        double safe = clampLogicalPower(requested);
        double movedDeg = unwrappedDeg - ksRampStartDeg;
        double speed = Math.abs(velocityTracker.getVelocityDegPerSec());

        if ((Math.abs(movedDeg) >= KS_BREAKAWAY_DEGREES
                && speed >= KS_BREAKAWAY_SPEED_DEG_PER_SEC)
                || Math.abs(movedDeg) >= KS_BREAKAWAY_FALLBACK_DEGREES) {
            lastMeasuredKs = Math.abs(safe);
            ksRampStatus = String.format("Done (%s): kS = %.4f (moved %.1f deg)",
                    ksRampReverse ? "CW" : "CCW", lastMeasuredKs, movedDeg);
            mode = BenchMode.IDLE;
            enterMode(BenchMode.IDLE, now);
            return;
        }
        if (softLimitClamped) {
            ksRampStatus = "Stopped: hit softLimitDegrees before breakaway";
            mode = BenchMode.IDLE;
            enterMode(BenchMode.IDLE, now);
            return;
        }
        double limit = effectiveBenchLimit();
        if (Math.abs(requested) >= limit) {
            ksRampStatus = String.format("Reached benchMaxPower (%.2f) with no motion", limit);
            mode = BenchMode.IDLE;
            enterMode(BenchMode.IDLE, now);
            return;
        }
        writeBothServos(safe);
    }

    private void runHoldAngle(long now) {
        if (!Double.isFinite(targetAngleDeg)) {
            turret.stop();
            writeBothServos(0.0);
            return;
        }
        if (Double.compare(targetAngleDeg, lastHoldTargetDeg) != 0) {
            lastHoldTargetDeg = targetAngleDeg;
            turret.holdAngle(targetAngleDeg);
            stepMetrics.start(now, wrappedDeg, targetAngleDeg);
            runawayGuard.reset();
        }
        turret.updateWithSampledAngle(null);
        lastTurretCommandPower = turret.getCommandedPower();
        stepMetrics.update(now, wrappedDeg, targetAngleDeg, params.toleranceDegrees);
        checkRunaway(now);
    }

    private void runAutoStep(long now) {
        double period = Double.isFinite(stepPeriodSec) && stepPeriodSec >= MIN_STEP_PERIOD_SEC
                ? stepPeriodSec : 2.0;
        if ((now - stepPhaseStartNanos) * 1e-9 >= period) {
            stepOnB = !stepOnB;
            stepPhaseStartNanos = now;
            activeStepTargetDeg = stepOnB ? stepAngleBDeg : stepAngleADeg;
            if (Double.isFinite(activeStepTargetDeg)) {
                turret.holdAngle(activeStepTargetDeg);
                stepMetrics.start(now, wrappedDeg, activeStepTargetDeg);
                runawayGuard.reset();
            }
        }
        if (!Double.isFinite(activeStepTargetDeg)) {
            turret.stop();
            writeBothServos(0.0);
            return;
        }
        turret.updateWithSampledAngle(null);
        lastTurretCommandPower = turret.getCommandedPower();
        stepMetrics.update(now, wrappedDeg, activeStepTargetDeg, params.toleranceDegrees);
        checkRunaway(now);
    }

    private void runVirtualTrack(long now) {
        VirtualMotion motion = virtualMotion != null ? virtualMotion : VirtualMotion.SINE_WAVE;
        if (motion != lastVirtualMotion) {
            lastVirtualMotion = motion;
            virtualStartNanos = now;
            trackingStats.reset();
            runawayGuard.reset();
            turret.stop();
            turret.trackHive(Turret.Cell.FAR);
        } else if (trackGainsChanged()) {
            latchTrackGains();
            trackingStats.reset();
        }
        double elapsedSec = Math.max(0.0, (now - virtualStartNanos) * 1e-9);
        Pose simPose = VirtualRobot.poseAt(
                elapsedSec, motion, virtualSineAmplitudeDeg,
                virtualSineFreqHz, virtualSpinDegPerSec);
        lastVirtualHeadingDeg = Math.toDegrees(simPose.heading());
        turret.updateWithSampledAngle(simPose);
        lastTurretCommandPower = turret.getCommandedPower();
        if (elapsedSec >= VIRTUAL_TRACK_WARMUP_SEC) {
            trackingStats.record(turret.getErrorDegrees());
        }
        checkRunaway(now);
    }

    private void latchTrackGains() {
        lastTrackKp = params.kP;
        lastTrackKd = params.kD;
        lastTrackKs = params.kS;
        lastTrackKv = params.kV;
    }

    private boolean trackGainsChanged() {
        return Double.compare(params.kP, lastTrackKp) != 0
                || Double.compare(params.kD, lastTrackKd) != 0
                || Double.compare(params.kS, lastTrackKs) != 0
                || Double.compare(params.kV, lastTrackKv) != 0;
    }

    private void checkRunaway(long now) {
        if (!runawayProtection) {
            runawayGuard.reset();
            return;
        }
        if (runawayGuard.update(now, lastAppliedPower, velocityTracker.getVelocityDegPerSec())) {
            safetyTripReason = "RUNAWAY TRIP: Turret moved opposite to command for >0.35s! "
                    + "Check encoderReversed / servo1Reversed / servo2Reversed.";
            mode = BenchMode.IDLE;
            enterMode(BenchMode.IDLE, now);
        }
    }

    private double readOpenLoopCommand() {
        double stick = -gamepad1.left_stick_x;
        if (Math.abs(stick) > STICK_DEADBAND) {
            double scaled = (Math.abs(stick) - STICK_DEADBAND) / (1.0 - STICK_DEADBAND);
            return Math.signum(stick) * scaled * effectiveBenchLimit();
        }
        return Double.isFinite(openLoopPower) ? openLoopPower : 0.0;
    }

    private double effectiveBenchLimit() {
        return Double.isFinite(benchMaxPower) ? Math.min(1.0, Math.abs(benchMaxPower)) : 0.0;
    }

    private double clampLogicalPower(double requestedLogical) {
        double clamped = clampPowerWithSoftLimit(
                requestedLogical, unwrappedDeg, benchMaxPower, softLimitDegrees);
        if (Double.isFinite(requestedLogical) && Math.abs(requestedLogical) > 1e-6
                && Math.abs(clamped) == 0.0 && effectiveBenchLimit() > 0.0) {
            softLimitClamped = true;
        }
        return clamped;
    }

    private void writeBothServos(double logicalPower) {
        if (servo1 != null) {
            setPwmEnabled(servo1, true);
            servo1.setPower(params.servo1Reversed ? -logicalPower : logicalPower);
        }
        if (servo2 != null) {
            setPwmEnabled(servo2, true);
            servo2.setPower(params.servo2Reversed ? -logicalPower : logicalPower);
        }
        lastAppliedPower = logicalPower;
    }

    private void acceptTurretServo1(double physicalPower) {
        double logical = params.servo1Reversed ? -physicalPower : physicalPower;
        double safe = clampLogicalPower(logical);
        if (servo1 != null) {
            setPwmEnabled(servo1, true);
            servo1.setPower(params.servo1Reversed ? -safe : safe);
        }
        lastAppliedPower = safe;
    }

    private void acceptTurretServo2(double physicalPower) {
        if (servo2 == null) return;
        double logical = params.servo2Reversed ? -physicalPower : physicalPower;
        double safe = clampLogicalPower(logical);
        setPwmEnabled(servo2, true);
        servo2.setPower(params.servo2Reversed ? -safe : safe);
    }

    private static void setPwmEnabled(CRServo servo, boolean enabled) {
        if (!(servo instanceof PwmControl)) return;
        PwmControl pwm = (PwmControl) servo;
        if (enabled) {
            if (!pwm.isPwmEnabled()) pwm.setPwmEnable();
        } else {
            if (pwm.isPwmEnabled()) pwm.setPwmDisable();
        }
    }

    private void emitTelemetry(long now) {
        double target = turret != null ? turret.getTargetAngleDegrees() : Double.NaN;
        double error = turret != null ? turret.getErrorDegrees() : Double.NaN;
        double velocity = velocityTracker.getVelocityDegPerSec();

        // --- Raw numeric keys for FTC Dashboard live graphing ---
        telemetry.addData("angleDeg", Double.isFinite(wrappedDeg) ? wrappedDeg : 0.0);
        telemetry.addData("targetDeg", Double.isFinite(target) ? target : 0.0);
        telemetry.addData("errorDeg", Double.isFinite(error) ? error : 0.0);
        telemetry.addData("velocityDegPerSec", Double.isFinite(velocity) ? velocity : 0.0);
        telemetry.addData("appliedPower", lastAppliedPower);
        telemetry.addData("tolPlusDeg", params.toleranceDegrees);
        telemetry.addData("tolMinusDeg", -params.toleranceDegrees);
        telemetry.addData("rawVoltage", Double.isFinite(lastRawVoltage) ? lastRawVoltage : 0.0);
        telemetry.addData("homeVoltage", Double.isFinite(params.homeVoltage) ? params.homeVoltage : 0.0);
        telemetry.addData("unwrappedDeg", Double.isFinite(unwrappedDeg) ? unwrappedDeg : 0.0);
        telemetry.addData("loopMs", loopMs);

        // --- Human-readable status & tuning guidance ---
        telemetry.addData("Mode (LB/RB, B=STOP, X=Zero)", activeMode);
        telemetry.addData("Profile / Hardware", "%s [%s, %s, %s]",
                activeProfile, servo1Name,
                singleServoBench ? "NONE (single-servo)" : servo2Name,
                encoderPortName);
        if (!Turret.validVoltage(lastRawVoltage, params.encoderMaxVoltage)) {
            telemetry.addData("ENCODER INVALID",
                    "rawVoltage=%.3f V (expected 0..%.3f V)",
                    lastRawVoltage, params.encoderMaxVoltage);
        }
        if (safetyTripReason != null) {
            telemetry.addData("SAFETY TRIP", safetyTripReason);
        }
        if (softLimitClamped) {
            telemetry.addData("SOFT LIMIT", "Clamped at +/- %.1f deg", softLimitDegrees);
        }
        if (effectiveBenchLimit() < Math.min(1.0, Math.abs(params.maxPower))) {
            telemetry.addData("Power cap notice",
                    "benchMaxPower=%.2f is capping Turret maxPower=%.2f",
                    effectiveBenchLimit(), params.maxPower);
        }

        telemetry.addData("Turret gains (edit in Turret." + activeProfile + ")",
                "kP=%.4f kD=%.5f kS=%.3f kV=%.5f tol=%.1f",
                params.kP, params.kD, params.kS, params.kV, params.toleranceDegrees);
        telemetry.addData("Turret signs / home",
                "homeV=%.4f encRev=%b s1Rev=%b s2Rev=%b",
                params.homeVoltage, params.encoderReversed,
                params.servo1Reversed, params.servo2Reversed);

        switch (activeMode) {
            case IDLE:
                telemetry.addLine("IDLE: X=zero (captures homeVoltage), turn turret CCW by hand to verify encoderReversed.");
                telemetry.addData("Raw / Home voltage (V)", "%.4f / %.4f (0..%.3f V)",
                        lastRawVoltage, params.homeVoltage, params.encoderMaxVoltage);
                telemetry.addData("Copy to Turret." + activeProfile + ".homeVoltage",
                        "%.4f", params.homeVoltage);
                break;
            case SERVO1_ONLY:
                telemetry.addLine("SERVO1_ONLY (Servo 2 freewheel): +cmd should turn CCW & raise angle.");
                telemetry.addData("Open-loop cmd (Stick X or D-pad)", "%.3f", openLoopPower);
                break;
            case SERVO2_ONLY:
                telemetry.addLine("SERVO2_ONLY (Servo 1 freewheel): +cmd should turn CCW & raise angle.");
                telemetry.addData("Open-loop cmd (Stick X or D-pad)", "%.3f", openLoopPower);
                break;
            case MANUAL_BOTH:
                telemetry.addLine("MANUAL_BOTH: Hold steady powers (e.g. 0.25, 0.5, 0.75) for >0.4s; Y=reset fit.");
                telemetry.addData("Open-loop cmd (Stick X or D-pad)", "%.3f", openLoopPower);
                double singleKv = singlePointKv(lastAppliedPower, params.kS, velocity);
                telemetry.addData("Single-pt kV (using params.kS)",
                        Double.isFinite(singleKv) ? String.format("%.5f", singleKv) : "hold speed >15 deg/s");
                telemetry.addData("OLS FF fit", ffFit.summary());
                break;
            case KS_RAMP:
                telemetry.addLine("KS_RAMP: Slowly ramping power until breakaway (2 deg).");
                telemetry.addData("kS ramp status", ksRampStatus);
                break;
            case HOLD_ANGLE:
                telemetry.addLine("HOLD_ANGLE: D-pad=0/+90/-90/180, A=+45, Y=-45, or edit targetAngleDeg.");
                addClosedLoopTelemetry(target, error);
                break;
            case AUTO_STEP:
                telemetry.addLine("AUTO_STEP: Graphing targetDeg vs angleDeg for live kP/kD tuning.");
                addClosedLoopTelemetry(target, error);
                break;
            case VIRTUAL_TRACK:
                double elapsedSec = Math.max(0.0, (now - virtualStartNanos) * 1e-9);
                telemetry.addLine("VIRTUAL_TRACK: Tune Turret." + activeProfile
                        + ".kV to minimize tracking RMS error; Y=reset stats.");
                telemetry.addData("Virtual heading (deg)", "%.1f", lastVirtualHeadingDeg);
                telemetry.addData("Aimed", turret.isAimed());
                telemetry.addData("Tracking stats",
                        elapsedSec < VIRTUAL_TRACK_WARMUP_SEC
                                ? String.format("Warming up (%.1fs)...",
                                        VIRTUAL_TRACK_WARMUP_SEC - elapsedSec)
                                : trackingStats.summary());
                break;
        }

        if (Double.isFinite(lastMeasuredKs)) {
            telemetry.addData("Last kS ramp result", "%.4f (%s)", lastMeasuredKs, ksRampStatus);
        }
        telemetry.update();
    }

    private void addClosedLoopTelemetry(double target, double error) {
        telemetry.addData("Aimed / Command", "%s | turretCmd=%.3f applied=%.3f",
                turret.isAimed() ? "AIMED" : "TURNING",
                lastTurretCommandPower, lastAppliedPower);
        telemetry.addData("Step metrics", stepMetrics.summary(error));
    }

    // --- Pure testable utilities ---

    static String resolveName(String override, String defaultName) {
        return override == null || override.trim().isEmpty() ? defaultName : override.trim();
    }

    static BenchMode cycleMode(BenchMode current, int delta) {
        BenchMode[] modes = BenchMode.values();
        int index = current == null ? 0 : current.ordinal();
        int next = Math.floorMod(index + delta, modes.length);
        return modes[next];
    }

    static double bumpOpenLoop(double current, double step) {
        double base = Double.isFinite(current) ? current : 0.0;
        double next = Math.round((base + step) * 1000.0) / 1000.0;
        return Math.max(-1.0, Math.min(1.0, next));
    }

    static double unwrapNextDegrees(double previousUnwrappedDeg, double nextWrappedDeg) {
        if (!Double.isFinite(nextWrappedDeg)) return Double.NaN;
        if (!Double.isFinite(previousUnwrappedDeg)) return nextWrappedDeg;
        double delta = Turret.wrapDegrees(nextWrappedDeg - Turret.wrapDegrees(previousUnwrappedDeg));
        return previousUnwrappedDeg + delta;
    }

    static double clampPowerWithSoftLimit(double requestedLogical, double unwrappedDeg,
                                          double maxPower, double softLimitDeg) {
        if (!Double.isFinite(requestedLogical) || !Double.isFinite(maxPower)) {
            return 0.0;
        }
        double limit = Math.min(1.0, Math.abs(maxPower));
        double clipped = Math.max(-limit, Math.min(limit, requestedLogical));
        if (Double.isFinite(softLimitDeg) && softLimitDeg > 0.0 && Double.isFinite(unwrappedDeg)) {
            if (unwrappedDeg >= softLimitDeg && clipped > 0.0) return 0.0;
            if (unwrappedDeg <= -softLimitDeg && clipped < 0.0) return 0.0;
        }
        return clipped;
    }

    static double singlePointKv(double appliedPower, double kS, double velocityDegPerSec) {
        if (!Double.isFinite(appliedPower) || !Double.isFinite(kS)
                || !Double.isFinite(velocityDegPerSec)) {
            return Double.NaN;
        }
        double absPower = Math.abs(appliedPower);
        double absVel = Math.abs(velocityDegPerSec);
        if (absVel < 15.0 || absPower <= kS + 0.02) {
            return Double.NaN;
        }
        return (absPower - kS) / absVel;
    }

    /** Rolling-window velocity estimator over unwrapped degrees. */
    static final class VelocityTracker {
        private static final int CAPACITY = 64;
        private static final long WINDOW_NANOS = 50_000_000L;

        private final long[] times = new long[CAPACITY];
        private final double[] angles = new double[CAPACITY];
        private int head;
        private int count;
        private double velocityDegPerSec;

        void reset() {
            head = 0;
            count = 0;
            velocityDegPerSec = 0.0;
        }

        void update(long nanos, double unwrappedDeg) {
            if (!Double.isFinite(unwrappedDeg)) {
                reset();
                return;
            }
            if (count > 0) {
                int newest = (head + count - 1) % CAPACITY;
                if (nanos <= times[newest]) {
                    return;
                }
                int ref = newest;
                for (int i = count - 1; i >= 0; i--) {
                    int idx = (head + i) % CAPACITY;
                    if (nanos - times[idx] <= WINDOW_NANOS) {
                        ref = idx;
                    } else {
                        break;
                    }
                }
                double dt = (nanos - times[ref]) * 1e-9;
                if (dt > 0.0) {
                    velocityDegPerSec = (unwrappedDeg - angles[ref]) / dt;
                }
            } else {
                velocityDegPerSec = 0.0;
            }

            if (count < CAPACITY) {
                int idx = (head + count) % CAPACITY;
                times[idx] = nanos;
                angles[idx] = unwrappedDeg;
                count++;
            } else {
                times[head] = nanos;
                angles[head] = unwrappedDeg;
                head = (head + 1) % CAPACITY;
            }
        }

        double getVelocityDegPerSec() {
            return velocityDegPerSec;
        }
    }

    /** Measures wrap-aware step rise time (90%), overshoot, and settling time. */
    static final class StepMetrics {
        private static final double MIN_STEP_DEGREES = 5.0;
        private static final double SETTLE_HOLD_SECONDS = 0.20;

        private boolean active;
        private long startNanos;
        private double stepDir;
        private double stepSizeDeg;
        private double riseTimeSec = Double.NaN;
        private double overshootDeg;
        private double settlingTimeSec = Double.NaN;
        private boolean settled;
        private long enteredToleranceNanos = Long.MIN_VALUE;

        void reset() {
            active = false;
            stepSizeDeg = 0.0;
            riseTimeSec = Double.NaN;
            overshootDeg = 0.0;
            settlingTimeSec = Double.NaN;
            settled = false;
            enteredToleranceNanos = Long.MIN_VALUE;
        }

        void start(long nanos, double startAngleDeg, double targetDeg) {
            reset();
            if (!Double.isFinite(startAngleDeg) || !Double.isFinite(targetDeg)) return;
            double initialError = Turret.wrapDegrees(targetDeg - startAngleDeg);
            if (Math.abs(initialError) < MIN_STEP_DEGREES) return;
            active = true;
            startNanos = nanos;
            stepDir = Math.signum(initialError);
            stepSizeDeg = Math.abs(initialError);
        }

        void update(long nanos, double angleDeg, double targetDeg, double toleranceDeg) {
            if (!active || !Double.isFinite(angleDeg) || !Double.isFinite(targetDeg)
                    || !Double.isFinite(toleranceDeg)) {
                return;
            }
            double elapsedSec = Math.max(0.0, (nanos - startNanos) * 1e-9);
            double remaining = Turret.wrapDegrees(targetDeg - angleDeg);
            double signedRemaining = remaining * stepDir;

            if (Double.isNaN(riseTimeSec) && signedRemaining <= 0.10 * stepSizeDeg) {
                riseTimeSec = elapsedSec;
            }
            if (signedRemaining < 0.0) {
                overshootDeg = Math.max(overshootDeg, -signedRemaining);
            }
            if (Math.abs(remaining) <= toleranceDeg) {
                if (enteredToleranceNanos == Long.MIN_VALUE) {
                    enteredToleranceNanos = nanos;
                }
                if (!settled && (nanos - enteredToleranceNanos) * 1e-9 >= SETTLE_HOLD_SECONDS) {
                    settled = true;
                    settlingTimeSec = Math.max(0.0, (enteredToleranceNanos - startNanos) * 1e-9);
                }
            } else {
                enteredToleranceNanos = Long.MIN_VALUE;
                settled = false;
                settlingTimeSec = Double.NaN;
            }
        }

        boolean isActive() { return active; }
        boolean isSettled() { return settled; }
        double getStepSizeDeg() { return stepSizeDeg; }
        double getRiseTimeSec() { return riseTimeSec; }
        double getOvershootDeg() { return overshootDeg; }
        double getOvershootPercent() {
            return stepSizeDeg > 0.0 ? 100.0 * overshootDeg / stepSizeDeg : 0.0;
        }
        double getSettlingTimeSec() { return settlingTimeSec; }

        String summary(double currentErrorDeg) {
            if (!active) {
                return "Step >=5 deg to measure rise/overshoot/settle";
            }
            return String.format(
                    "Step %.0f deg | Rise %s | Settle %s | Over %.1f deg (%.1f%%) | Err %.1f deg",
                    stepSizeDeg,
                    Double.isFinite(riseTimeSec) ? String.format("%.2fs", riseTimeSec) : "--",
                    settled ? String.format("%.2fs", settlingTimeSec) : "--",
                    overshootDeg,
                    getOvershootPercent(),
                    Double.isFinite(currentErrorDeg) ? currentErrorDeg : 0.0);
        }
    }

    /** Power-binned steady-state ordinary least squares fit for |u| = kS + kV * |omega|. */
    static final class FeedforwardFit {
        private static final double MIN_POWER = 0.10;
        private static final double POWER_TOLERANCE = 0.005;
        private static final double STEADY_DELAY_SEC = 0.35;
        private static final double MIN_SPEED_DEG_PER_SEC = 15.0;

        private static final class Bucket {
            double powerSum;
            double speedSum;
            int count;

            void add(double absPower, double absSpeed) {
                powerSum += absPower;
                speedSum += absSpeed;
                count++;
            }

            double meanPower() { return powerSum / count; }
            double meanSpeed() { return speedSum / count; }
        }

        private final Map<Integer, Bucket> buckets = new LinkedHashMap<>();
        private double stablePower = Double.NaN;
        private long stableSinceNanos = Long.MIN_VALUE;

        void reset() {
            buckets.clear();
            resetStability();
        }

        void resetStability() {
            stablePower = Double.NaN;
            stableSinceNanos = Long.MIN_VALUE;
        }

        void update(long nanos, double appliedPower, double velocityDegPerSec) {
            if (!Double.isFinite(appliedPower) || !Double.isFinite(velocityDegPerSec)) {
                resetStability();
                return;
            }
            double absPower = Math.abs(appliedPower);
            if (absPower < MIN_POWER) {
                resetStability();
                return;
            }
            if (Double.isNaN(stablePower) || Math.abs(appliedPower - stablePower) > POWER_TOLERANCE) {
                stablePower = appliedPower;
                stableSinceNanos = nanos;
                return;
            }
            if ((nanos - stableSinceNanos) * 1e-9 >= STEADY_DELAY_SEC
                    && Math.abs(velocityDegPerSec) >= MIN_SPEED_DEG_PER_SEC) {
                addSample(absPower, Math.abs(velocityDegPerSec));
            }
        }

        void addSample(double absPower, double absSpeedDegPerSec) {
            int bin = (int) Math.round(absPower * 20.0);
            Bucket bucket = buckets.get(bin);
            if (bucket == null) {
                bucket = new Bucket();
                buckets.put(bin, bucket);
            }
            bucket.add(absPower, absSpeedDegPerSec);
        }

        int getBinCount() { return buckets.size(); }

        Result compute() {
            int n = buckets.size();
            if (n < 2) return new Result(false, n, Double.NaN, Double.NaN, Double.NaN);
            double sumX = 0.0;
            double sumY = 0.0;
            for (Bucket b : buckets.values()) {
                sumX += b.meanSpeed();
                sumY += b.meanPower();
            }
            double meanX = sumX / n;
            double meanY = sumY / n;
            double sxx = 0.0;
            double sxy = 0.0;
            double syy = 0.0;
            for (Bucket b : buckets.values()) {
                double dx = b.meanSpeed() - meanX;
                double dy = b.meanPower() - meanY;
                sxx += dx * dx;
                sxy += dx * dy;
                syy += dy * dy;
            }
            if (sxx <= 1e-6) return new Result(false, n, Double.NaN, Double.NaN, Double.NaN);
            double kV = sxy / sxx;
            double kS = meanY - kV * meanX;
            double r2 = syy > 1e-12 ? (sxy * sxy) / (sxx * syy) : 1.0;
            return new Result(true, n, kS, kV, r2);
        }

        String summary() {
            Result r = compute();
            if (!r.valid) {
                return String.format("%d/2+ power levels sampled (hold >=2 distinct powers)", r.bins);
            }
            return String.format("%d pts: kS=%.4f, kV=%.5f (R^2=%.3f)",
                    r.bins, r.kS, r.kV, r.rSquared);
        }

        static final class Result {
            final boolean valid;
            final int bins;
            final double kS;
            final double kV;
            final double rSquared;

            Result(boolean valid, int bins, double kS, double kV, double rSquared) {
                this.valid = valid;
                this.bins = bins;
                this.kS = kS;
                this.kV = kV;
                this.rSquared = rSquared;
            }
        }
    }

    /** Trips if closed-loop commands drive the turret away from the commanded direction. */
    static final class RunawayGuard {
        private static final double MIN_POWER = 0.25;
        private static final double MIN_SPEED_DEG_PER_SEC = 25.0;
        private static final double TRIP_DURATION_SEC = 0.35;

        private long wrongWaySinceNanos = Long.MIN_VALUE;

        void reset() {
            wrongWaySinceNanos = Long.MIN_VALUE;
        }

        boolean update(long nanos, double logicalPower, double velocityDegPerSec) {
            if (!Double.isFinite(logicalPower) || !Double.isFinite(velocityDegPerSec)) {
                reset();
                return false;
            }
            boolean wrongWay = Math.abs(logicalPower) >= MIN_POWER
                    && Math.abs(velocityDegPerSec) >= MIN_SPEED_DEG_PER_SEC
                    && Math.signum(logicalPower) != Math.signum(velocityDegPerSec);
            if (!wrongWay) {
                wrongWaySinceNanos = Long.MIN_VALUE;
                return false;
            }
            if (wrongWaySinceNanos == Long.MIN_VALUE) {
                wrongWaySinceNanos = nanos;
                return false;
            }
            return (nanos - wrongWaySinceNanos) * 1e-9 >= TRIP_DURATION_SEC;
        }
    }

    /** RMS and peak tracking error tracker for VIRTUAL_TRACK mode. */
    static final class TrackingStats {
        private long count;
        private double sumSq;
        private double peakAbs;

        void reset() {
            count = 0;
            sumSq = 0.0;
            peakAbs = 0.0;
        }

        void record(double errorDeg) {
            if (!Double.isFinite(errorDeg)) return;
            count++;
            sumSq += errorDeg * errorDeg;
            peakAbs = Math.max(peakAbs, Math.abs(errorDeg));
        }

        double getRmsErrorDeg() {
            return count > 0 ? Math.sqrt(sumSq / count) : Double.NaN;
        }

        double getPeakErrorDeg() {
            return count > 0 ? peakAbs : Double.NaN;
        }

        String summary() {
            if (count == 0) return "Collecting...";
            return String.format("RMS %.2f deg | Peak %.2f deg (n=%d)",
                    getRmsErrorDeg(), getPeakErrorDeg(), count);
        }
    }

    /** Generates a virtual spinning/oscillating robot pose aimed near 0 deg at t=0. */
    static final class VirtualRobot {
        static final double ROBOT_X = 100.0;
        static final double ROBOT_Y = 110.0;
        private static final double BLUE_FAR_CELL_X = Turret.BLUE_TOP.x;
        private static final double BLUE_FAR_CELL_Y = Turret.BLUE_TOP.y;
        static final double BASE_HEADING_RAD =
                Math.atan2(BLUE_FAR_CELL_Y - ROBOT_Y, BLUE_FAR_CELL_X - ROBOT_X);

        static Pose poseAt(double elapsedSec, VirtualMotion motion,
                           double sineAmpDeg, double sineFreqHz, double spinDegPerSec) {
            double t = Double.isFinite(elapsedSec) && elapsedSec >= 0.0 ? elapsedSec : 0.0;
            double offsetRad;
            if (motion == VirtualMotion.CONSTANT_SPIN) {
                double rate = Double.isFinite(spinDegPerSec) ? spinDegPerSec : 0.0;
                offsetRad = Math.toRadians(rate) * t;
            } else {
                double amp = Double.isFinite(sineAmpDeg) ? sineAmpDeg : 0.0;
                double freq = Double.isFinite(sineFreqHz) && sineFreqHz >= 0.0 ? sineFreqHz : 0.0;
                offsetRad = Math.toRadians(amp) * Math.sin(2.0 * Math.PI * freq * t);
            }
            return new Pose(ROBOT_X, ROBOT_Y, BASE_HEADING_RAD + offsetRad);
        }
    }
}
