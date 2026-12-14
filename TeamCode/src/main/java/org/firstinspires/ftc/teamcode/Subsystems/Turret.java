package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/** Odometry-based hive aiming. Angles are robot-relative, positive counter-clockwise. */
@Config
public final class Turret {
    public static final class Params {
        // Hidden from dashboard tuning.
        private final String name;
        // Turret position relative to robot center.
        public double forwardOffsetInches;
        public double leftOffsetInches;
        // Raw Axon analog voltage when pointing at homeAngleDegrees.
        public double homeVoltage = 0.0;
        public double encoderMaxVoltage = ENCODER_MAX_VOLTAGE;
        // Reject encoder jumps that exceed the mechanism's possible rotation speed.
        public double encoderMaxRateDegPerSec = 0.0;
        public double homeAngleDegrees = 0.0;
        public double aimTrimDegrees = 0.0;
        public boolean encoderReversed = false;
        // Positive power should turn both servos counter-clockwise.
        public boolean servo1Reversed = false;
        public boolean servo2Reversed = false;
        public double kP = 0.015;
        public double kD = 0.0005;
        public double kS = 0.04;
        public double kV = 0.0;
        public double maxPower = 1.0;
        public double toleranceDegrees = 2.0;
        // Once correction starts, finish closer to target before releasing feedback.
        public double feedbackHysteresisDegrees = 0.0;
        // Limit the aim setpoint speed on large turns. Zero disables the limit.
        public double largeTurnRateDegPerSec = 0.0;
        public double largeTurnKv = 0.0;
        // Change in normalized servo power per second during a sweep. Zero disables it.
        public double largeTurnPowerRate = 2.5;

        public Params(String name, double forwardOffsetInches, double leftOffsetInches) {
            this.name = name;
            this.forwardOffsetInches = forwardOffsetInches;
            this.leftOffsetInches = leftOffsetInches;
        }
    }

    public static Params NECTAR = new Params("Nectar", -4.51, 4.19);
    public static Params POLLEN = new Params("Pollen", -4.51, -4.25);

    static {
        POLLEN.kP = 0.007750;
        POLLEN.kD = 0.000325;
        POLLEN.kS = 0.070000;
        POLLEN.encoderMaxVoltage = 3.166;
        POLLEN.encoderMaxRateDegPerSec = 1000.0;
        POLLEN.largeTurnRateDegPerSec = 85.0;
        POLLEN.largeTurnKv = 0.001250;
        POLLEN.feedbackHysteresisDegrees = 0.8;
    }

    public static final String NECTAR_ENCODER_PORT = "NectarServoE";
    public static final String POLLEN_ENCODER_PORT = "PollenServoE";

    // Pedro field inches; hives pivot at y = 72.
    public static double hiveOffsetInches = 12.75;
    // Plan-view distance to the raised opening's area centroid, measured on the front
    // face of the am-5866 goal rib in Field3d_20262027FTCFieldV1 (inches).
    public static double cellAimOffsetInches = 16.45;
    public static double sideHysteresisInches = 3.0;

    private static final double FIELD_CENTER = 72.0;
    private static final double LARGE_TURN_DEGREES = 100.0;
    private static final double HALF_TURN_HYSTERESIS_DEGREES = 5.0;
    private static final double MAX_SLEW_INTERVAL_SECONDS = 0.05;
    private static final double LARGE_TURN_ACCEL_SECONDS = 0.14;
    private static final double LARGE_TURN_BRAKE_SECONDS = 0.25;
    private static final double LARGE_TURN_DERIVATIVE_FILTER_SECONDS = 0.03;
    private static final double LARGE_TURN_APPROACH_DEGREES = 25.0;
    private static final double LARGE_TURN_CRUISE_FEEDBACK = 0.04;
    private static final double FRICTION_BLEND_DEG_PER_SEC = 30.0;
    private static final double ENCODER_JUMP_MARGIN_DEGREES = 2.0;
    private static final double ENCODER_TIMEOUT_SECONDS = 0.04;
    public static final double ENCODER_MAX_VOLTAGE = 3.3;
    // Allow 50 mV of endpoint measurement error, then clamp to the nominal [0, 3.3] V range.
    public static final double ENCODER_VOLTAGE_MARGIN = 0.05;

    public enum Cell { AUDIENCE, FAR }

    private enum Mode { IDLE, TRACK_HIVE, HOLD_ANGLE }

    private final Params params;
    private final Alliance alliance;
    private final DoubleSupplier readVoltage;
    private final DoubleConsumer servo1;
    private final DoubleConsumer servo2;
    private final LongSupplier clock;

    private Mode mode = Mode.IDLE;
    private double holdDegrees;
    private int hiveSide;
    private int cellSide;
    private Cell raisedCell;
    private double targetX = Double.NaN;
    private double targetY = Double.NaN;
    private double distanceInches = Double.NaN;
    private double hiveAimDegrees = Double.NaN;

    private double lastEncoderVoltage = Double.NaN;
    private double angleDegrees = Double.NaN;
    private double acceptedEncoderDegrees = Double.NaN;
    private long acceptedEncoderNanos;
    private int rejectedEncoderSamples;
    private double targetDegrees = Double.NaN;
    private double errorDegrees = Double.NaN;
    private double power;
    private boolean hasPrevious;
    private double previousTarget;
    private double previousError;
    private long previousNanos;
    private double slewTargetDegrees = Double.NaN;
    private double slewDirection;
    private double slewSpeed;
    private double largeTurnErrorRate;
    private boolean feedbackActive;

    public static Turret nectar(HardwareMap hardwareMap, String encoderName, Alliance alliance) {
        return new Turret(hardwareMap, NECTAR, "nectarTurret1", "nectarTurret2",
                encoderName, alliance);
    }

    public static Turret pollen(HardwareMap hardwareMap, String encoderName, Alliance alliance) {
        return new Turret(hardwareMap, POLLEN, "pollenTurret1", "pollenTurret2",
                encoderName, alliance);
    }

    public Turret(HardwareMap hardwareMap, Params params, String servo1Name, String servo2Name,
                  String encoderName, Alliance alliance) {
        this(params, alliance,
                hardwareMap.get(AnalogInput.class, encoderName)::getVoltage,
                hardwareMap.get(CRServo.class, servo1Name)::setPower,
                hardwareMap.get(CRServo.class, servo2Name)::setPower,
                System::nanoTime);
    }

    public Turret(Params params, Alliance alliance, DoubleSupplier readVoltage,
                  DoubleConsumer servo1, DoubleConsumer servo2, LongSupplier clock) {
        this.params = params;
        this.alliance = alliance != null ? alliance : Alliance.UNKNOWN;
        this.readVoltage = readVoltage;
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.clock = clock;
        applyPower(0);
        angleDegrees = readRawAngle();
    }

    /** Capture the current valid analog voltage as physical home (homeAngleDegrees). */
    public boolean zero() {
        double voltage = readVoltage.getAsDouble();
        lastEncoderVoltage = voltage;
        if (!validVoltage(voltage, params.encoderMaxVoltage)) {
            return false;
        }
        params.homeVoltage = clampVoltage(voltage, params.encoderMaxVoltage);
        angleDegrees = voltageToAngleDegrees(voltage, params);
        acceptedEncoderDegrees = angleDegrees;
        acceptedEncoderNanos = clock.getAsLong();
        clearTarget();
        return true;
    }

    /** Assumes the cell on the robot's side is raised. */
    public void trackHive() {
        trackHive(null);
    }

    /** Tracks the specified raised cell across midfield. Call again when the hive tips. */
    public void trackHive(Cell raisedCell) {
        this.raisedCell = raisedCell;
        if (mode != Mode.TRACK_HIVE) clearTarget();
        mode = Mode.TRACK_HIVE;
    }

    public void holdAngle(double degrees) {
        if (mode != Mode.HOLD_ANGLE || degrees != holdDegrees) clearTarget();
        mode = Mode.HOLD_ANGLE;
        holdDegrees = degrees;
    }

    public void stop() {
        mode = Mode.IDLE;
        clearTarget();
        applyPower(0);
    }

    /** Call after odometry updates. Movement requires trackHive() or holdAngle(). */
    public void update(Pose robotPose) {
        long now = clock.getAsLong();
        sampleAngleDegrees(now);
        updateControl(robotPose, now);
    }

    /** Sample before checking travel limits in bench OpModes. */
    public double sampleAngleDegrees() {
        return sampleAngleDegrees(clock.getAsLong());
    }

    /** Run control using the encoder sample already checked by the caller. */
    public void updateWithSampledAngle(Pose robotPose) {
        updateControl(robotPose, clock.getAsLong());
    }

    private void updateControl(Pose robotPose, long now) {
        aimAtHive(robotPose);

        double target = mode == Mode.TRACK_HIVE ? hiveAimDegrees
                : mode == Mode.HOLD_ANGLE ? holdDegrees : Double.NaN;
        double error = wrapDegrees(target - angleDegrees);
        if (!Double.isFinite(error)) {
            clearTarget();
            applyPower(0);
            return;
        }
        double hysteresis = params.feedbackHysteresisDegrees;
        double tolerance = params.toleranceDegrees;
        double finishTolerance = Double.isFinite(hysteresis) && hysteresis > 0.0
                ? Math.max(0.0, tolerance - hysteresis) : tolerance;
        if (!Double.isNaN(slewTargetDegrees) && Math.abs(error) <= finishTolerance) {
            resetControlHistory();
        }

        double seconds = hasPrevious ? (now - previousNanos) * 1e-9 : 0.0;
        double controlTarget = slewLargeTurn(target, error, seconds);
        double controlError = wrapDegrees(controlTarget - angleDegrees);
        double targetRate = 0.0;
        double errorRate = 0.0;
        if (seconds > 0.0) {
            targetRate = wrapDegrees(controlTarget - previousTarget) / seconds;
            errorRate = wrapDegrees(controlError - previousError) / seconds;
        }
        previousTarget = controlTarget;
        previousError = controlError;
        previousNanos = now;
        hasPrevious = true;
        targetDegrees = target;
        errorDegrees = error;
        // Follow a moving setpoint continuously. The aiming deadband applies once it stops.
        if (!Double.isNaN(slewTargetDegrees) && targetRate != 0.0
                && Double.isFinite(params.largeTurnKv) && params.largeTurnKv > 0.0) {
            feedbackActive = true;
            largeTurnErrorRate += (errorRate - largeTurnErrorRate)
                    * seconds / (LARGE_TURN_DERIVATIVE_FILTER_SECONDS + seconds);
            double friction = Math.max(-1.0, Math.min(1.0, targetRate / FRICTION_BLEND_DEG_PER_SEC));
            double correction = params.kP * controlError + params.kD * largeTurnErrorRate;
            boolean cruising = Math.abs(error) > LARGE_TURN_APPROACH_DEGREES;
            if (cruising && Math.abs(targetRate) >= 0.65 * params.largeTurnRateDegPerSec) {
                // Let the drive term carry the sweep. Increase feedback authority if it falls behind.
                double limit = LARGE_TURN_CRUISE_FEEDBACK + 0.01 * Math.max(0.0, Math.abs(controlError) - 5.0);
                correction = Math.max(-limit, Math.min(limit, correction));
            }
            double command = params.largeTurnKv * targetRate + params.kS * friction + correction;
            double powerRate = params.largeTurnPowerRate;
            if (cruising && Double.isFinite(powerRate) && powerRate > 0.0) {
                double change = powerRate * Math.min(MAX_SLEW_INTERVAL_SECONDS, seconds);
                command = Math.max(power - change, Math.min(power + change, command));
            }
            applyPower(command);
            return;
        }
        largeTurnErrorRate = 0.0;
        double command = params.kV * targetRate;
        feedbackActive = Math.abs(controlError) > (feedbackActive ? finishTolerance : tolerance);
        if (feedbackActive) {
            command += params.kP * controlError + params.kD * errorRate
                    + params.kS * Math.signum(controlError);
        }
        applyPower(command);
    }

    private double slewLargeTurn(double target, double error, double seconds) {
        double rate = params.largeTurnRateDegPerSec;
        if (!Double.isFinite(rate) || rate <= 0.0) {
            slewTargetDegrees = Double.NaN;
            slewSpeed = 0.0;
            return target;
        }
        if (Double.isNaN(slewTargetDegrees)) {
            if (Math.abs(error) <= LARGE_TURN_DEGREES) return target;
            slewTargetDegrees = angleDegrees;
            slewDirection = Math.signum(error);
            return slewTargetDegrees;
        }

        double remaining = wrapDegrees(target - slewTargetDegrees);
        // Stick with the chosen turn direction when either path is nearly a half turn.
        if (Math.abs(remaining) >= 180.0 - HALF_TURN_HYSTERESIS_DEGREES
                && remaining * slewDirection < 0.0) {
            remaining += 360.0 * slewDirection;
        }
        double direction = Math.signum(remaining);
        if (direction != slewDirection) slewSpeed = 0.0;
        double interval = Math.max(0.0, Math.min(MAX_SLEW_INTERVAL_SECONDS, seconds));
        double brakeSpeed = Math.sqrt(2.0 * rate * Math.abs(remaining) / LARGE_TURN_BRAKE_SECONDS);
        slewSpeed = Math.min(Math.min(rate, brakeSpeed), slewSpeed + rate * interval / LARGE_TURN_ACCEL_SECONDS);
        double step = slewSpeed * interval;
        if (Math.abs(remaining) <= step) {
            slewTargetDegrees = Math.abs(error) <= LARGE_TURN_DEGREES ? Double.NaN : target;
            slewSpeed = 0.0;
            return target;
        }

        slewDirection = direction;
        slewTargetDegrees = wrapDegrees(slewTargetDegrees + slewDirection * step);
        return slewTargetDegrees;
    }

    private void aimAtHive(Pose robot) {
        if (robot == null || !Double.isFinite(robot.x()) || !Double.isFinite(robot.y())
                || !Double.isFinite(robot.heading())) {
            hiveAimDegrees = Double.NaN;
            return;
        }

        int previousHive = hiveSide;
        int previousCell = cellSide;
        // Unknown alliance uses the robot's half of the field.
        hiveSide = alliance == Alliance.RED ? -1
                : alliance == Alliance.BLUE ? 1 : sideOf(robot.x(), hiveSide);
        cellSide = raisedCell == null ? sideOf(robot.y(), cellSide)
                : raisedCell == Cell.AUDIENCE ? -1 : 1;
        // Target switches must not count as motion.
        if (hiveSide != previousHive || cellSide != previousCell) resetControlHistory();
        targetX = FIELD_CENTER + hiveSide * hiveOffsetInches;
        targetY = FIELD_CENTER + cellSide * cellAimOffsetInches;

        double heading = robot.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double turretX = robot.x() + params.forwardOffsetInches * cos - params.leftOffsetInches * sin;
        double turretY = robot.y() + params.forwardOffsetInches * sin + params.leftOffsetInches * cos;
        double dx = targetX - turretX;
        double dy = targetY - turretY;
        distanceInches = Math.hypot(dx, dy);
        hiveAimDegrees = wrapDegrees(
                Math.toDegrees(Math.atan2(dy, dx) - heading) + params.aimTrimDegrees);
    }

    private static int sideOf(double coordinate, int previous) {
        if (previous == 0) return coordinate < FIELD_CENTER ? -1 : 1;
        if (coordinate < FIELD_CENTER - sideHysteresisInches) return -1;
        if (coordinate > FIELD_CENTER + sideHysteresisInches) return 1;
        return previous;
    }

    private double sampleAngleDegrees(long now) {
        double candidate = readRawAngle();
        double rate = params.encoderMaxRateDegPerSec;
        double elapsed = Math.max(0.0, (now - acceptedEncoderNanos) * 1e-9);
        if (Double.isFinite(candidate) && Double.isFinite(acceptedEncoderDegrees)
                && Double.isFinite(rate) && rate > 0.0
                && Math.abs(wrapDegrees(candidate - acceptedEncoderDegrees))
                        > rate * elapsed + ENCODER_JUMP_MARGIN_DEGREES) {
            rejectedEncoderSamples++;
            angleDegrees = elapsed < ENCODER_TIMEOUT_SECONDS ? acceptedEncoderDegrees : Double.NaN;
        } else {
            acceptedEncoderDegrees = candidate;
            acceptedEncoderNanos = now;
            angleDegrees = candidate;
        }
        return angleDegrees;
    }

    private double readRawAngle() {
        double voltage = readVoltage.getAsDouble();
        lastEncoderVoltage = voltage;
        return voltageToAngleDegrees(voltage, params);
    }

    public static boolean validVoltage(double voltage) {
        return validVoltage(voltage, ENCODER_MAX_VOLTAGE);
    }

    public static boolean validVoltage(double voltage, double maxVoltage) {
        return Double.isFinite(maxVoltage) && maxVoltage > 0.0 && Double.isFinite(voltage)
                && voltage >= -ENCODER_VOLTAGE_MARGIN
                && voltage <= maxVoltage + ENCODER_VOLTAGE_MARGIN;
    }

    private static double clampVoltage(double voltage, double maxVoltage) {
        return Math.max(0.0, Math.min(maxVoltage, voltage));
    }

    /** Converts a 1:1 Axon analog encoder reading (0..3.3 V) to wrapped degrees in (-180, 180]. */
    public static double voltageToAngleDegrees(double voltage, double homeVoltage,
                                               double homeAngleDegrees, boolean reversed) {
        return voltageToAngleDegrees(voltage, homeVoltage, homeAngleDegrees, reversed,
                ENCODER_MAX_VOLTAGE);
    }

    public static double voltageToAngleDegrees(double voltage, Params params) {
        return voltageToAngleDegrees(voltage, params.homeVoltage, params.homeAngleDegrees,
                params.encoderReversed, params.encoderMaxVoltage);
    }

    private static double voltageToAngleDegrees(double voltage, double homeVoltage,
                                                double homeAngleDegrees, boolean reversed,
                                                double maxVoltage) {
        if (!validVoltage(voltage, maxVoltage) || !validVoltage(homeVoltage, maxVoltage)
                || !Double.isFinite(homeAngleDegrees)) {
            return Double.NaN;
        }
        double turns = (clampVoltage(voltage, maxVoltage) - clampVoltage(homeVoltage, maxVoltage))
                / maxVoltage;
        return wrapDegrees(homeAngleDegrees + (reversed ? -360.0 : 360.0) * turns);
    }

    private void clearTarget() {
        targetDegrees = Double.NaN;
        errorDegrees = Double.NaN;
        resetControlHistory();
    }

    private void resetControlHistory() {
        hasPrevious = false;
        slewTargetDegrees = Double.NaN;
        slewSpeed = 0.0;
        largeTurnErrorRate = 0.0;
        feedbackActive = false;
    }

    private void applyPower(double requested) {
        double limit = Math.min(1.0, Math.abs(params.maxPower));
        double clipped = Math.max(-limit, Math.min(limit, requested));
        power = Double.isFinite(clipped) ? clipped : 0.0;
        servo1.accept(params.servo1Reversed ? -power : power);
        servo2.accept(params.servo2Reversed ? -power : power);
    }

    public boolean isAimed() {
        return Math.abs(errorDegrees) <= params.toleranceDegrees;
    }

    /** Turret-to-cell distance in inches; NaN until a valid pose. */
    public double getDistanceToTarget() {
        return distanceInches;
    }

    public double getLastEncoderVoltage() {
        return lastEncoderVoltage;
    }

    public int getRejectedEncoderSamples() {
        return rejectedEncoderSamples;
    }

    public double getAngleDegrees() {
        return wrapDegrees(angleDegrees);
    }

    public double getTargetAngleDegrees() {
        return targetDegrees;
    }

    public double getErrorDegrees() {
        return errorDegrees;
    }

    public double getTargetX() {
        return targetX;
    }

    public double getTargetY() {
        return targetY;
    }

    public double getCommandedPower() {
        return power;
    }

    public void addTelemetry(Telemetry telemetry) {
        String name = params.name + " turret";
        telemetry.addData(name, !Double.isFinite(angleDegrees) ? "Invalid encoder"
                : mode == Mode.IDLE ? "Idle" : isAimed() ? "Aimed" : "Turning");
        telemetry.addData(name + " angle / target (deg, +left)", "%s / %s",
                Double.isFinite(angleDegrees) ? String.format("%.1f", getAngleDegrees()) : "invalid",
                Double.isNaN(targetDegrees) ? "none" : String.format("%.1f", targetDegrees));
        telemetry.addData(name + " encoder (V)", "%.3f (home %.3f)",
                lastEncoderVoltage, params.homeVoltage);
        if (cellSide == 0) {
            telemetry.addData(name + " aim", "Waiting for a valid pose");
        } else {
            telemetry.addData(name + " aim", "%s hive%s, %s cell, %.1f in at %.1f deg",
                    hiveSide < 0 ? "Red" : "Blue",
                    alliance == Alliance.UNKNOWN ? " (nearest, no cached alliance)" : "",
                    cellSide < 0 ? "audience" : "far", distanceInches, hiveAimDegrees);
        }
    }

    /** Wraps to (-180, 180]. */
    public static double wrapDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) return wrapped - 360.0;
        if (wrapped <= -180.0) return wrapped + 360.0;
        return wrapped == 0.0 ? 0.0 : wrapped;
    }
}
