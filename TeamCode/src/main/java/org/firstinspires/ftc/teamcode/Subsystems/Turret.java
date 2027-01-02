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
    /** Pivot relative to robot center, plus a counter-clockwise aiming correction. */
    public static class AimOffsets {
        public volatile double forwardOffsetInches;
        public volatile double leftOffsetInches;
        public volatile double aimTrimDegrees;

        public void copyFrom(AimOffsets source) {
            forwardOffsetInches = source.forwardOffsetInches;
            leftOffsetInches = source.leftOffsetInches;
            aimTrimDegrees = source.aimTrimDegrees;
        }
    }

    public static final class Params extends AimOffsets {
        // Hidden from dashboard tuning.
        private final String name;
        // Raw Axon analog voltage when pointing at homeAngleDegrees.
        public double homeVoltage = 0.0;
        public double encoderMaxVoltage = ENCODER_MAX_VOLTAGE;
        // Reject encoder jumps that exceed the mechanism's possible rotation speed.
        public double encoderMaxRateDegPerSec = 0.0;
        public double homeAngleDegrees = 0.0;
        public boolean encoderReversed = false;
        // Positive power should turn both servos counter-clockwise.
        public boolean servo1Reversed = false;
        public boolean servo2Reversed = false;
        public double kP = 0.015;
        public double kD = 0.0005;
        public double kS = 0.04;
        public double kV = 0.0;
        public double maxPower = 1.0;
        // Limits how fast servo power ramps up (power/sec) to prevent dual-MK2 startup inrush/backlash jitter; 0 disables.
        public double maxPowerAccelPerSec = 0.0;
        public double toleranceDegrees = 1.0;
        // Once correction starts, finish closer to target before releasing feedback.
        public double feedbackHysteresisDegrees = 0.0;

        public Params(String name, double forwardOffsetInches, double leftOffsetInches) {
            this.name = name;
            this.forwardOffsetInches = forwardOffsetInches;
            this.leftOffsetInches = leftOffsetInches;
        }
    }

    public static Params NECTAR = new Params("Nectar", -4.23, 4.25);
    public static Params POLLEN = new Params("Pollen", -4.65, -4.25);

    static {
        NECTAR.kP = 0.0043;
        NECTAR.kD = 0;
        NECTAR.kS = 0.097;
        NECTAR.maxPower = 1.0;
        NECTAR.maxPowerAccelPerSec = 6.0;
        NECTAR.homeVoltage = 2.394;
        NECTAR.encoderMaxVoltage = 3.189;
        NECTAR.encoderReversed = false;
        NECTAR.servo1Reversed = false;
        NECTAR.servo2Reversed = false;
        NECTAR.encoderMaxRateDegPerSec = 900.0;
        NECTAR.feedbackHysteresisDegrees = 0.5;

        POLLEN.kP = 0.0048;
        POLLEN.kD = 0;
        POLLEN.kS = 0.090;
        POLLEN.maxPower = 1.0;
        POLLEN.maxPowerAccelPerSec = 6.0;
        POLLEN.homeVoltage = 1.8860000000000001;
        POLLEN.encoderMaxVoltage = 3.183;
        POLLEN.encoderReversed = false;
        POLLEN.servo1Reversed = false;
        POLLEN.servo2Reversed = false;
        POLLEN.encoderMaxRateDegPerSec = 900.0;
        POLLEN.feedbackHysteresisDegrees = 0.5;
    }

    public static final String NECTAR_ENCODER_PORT = "NectarServoE";
    public static final String POLLEN_ENCODER_PORT = "PollenServoE";

    /** Field-frame hive cell position in Pedro inches. */
    public static final class HivePosition {
        public volatile double x;
        public volatile double y;

        public HivePosition(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    // Pedro field inches (bottom = audience cell, top = far cell).
    public static HivePosition RED_BOTTOM = new HivePosition(58.0, 54.85);
    public static HivePosition RED_TOP = new HivePosition(58.0, 86.65);
    public static HivePosition BLUE_BOTTOM = new HivePosition(83.5, 54.85);
    public static HivePosition BLUE_TOP = new HivePosition(83.5, 86.65);
    public static double sideHysteresisInches = 3.0;

    private static final double HALF_TURN_HYSTERESIS_DEGREES = 5.0;
    private static final double DERIVATIVE_FILTER_SECONDS = 0.030;
    private static final double DEFAULT_ACCEL_STEP_SECONDS = 0.02;
    private static final double MAX_ACCEL_STEP_SECONDS = 0.05;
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
    private boolean sampleRejected;
    private double targetDegrees = Double.NaN;
    private double errorDegrees = Double.NaN;
    private double power;
    private boolean hasPrevious;
    private double previousTarget;
    private double previousError;
    private long previousNanos;
    private double filteredErrorRate;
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
        sampleRejected = false;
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
        update(robotPose, params);
    }

    void update(Pose robotPose, AimOffsets offsets) {
        long now = clock.getAsLong();
        sampleAngleDegrees(now);
        updateControl(robotPose, now, offsets);
    }

    /** Sample before checking travel limits in bench OpModes. */
    public double sampleAngleDegrees() {
        return sampleAngleDegrees(clock.getAsLong());
    }

    /** Run control using the encoder sample already checked by the caller. */
    public void updateWithSampledAngle(Pose robotPose) {
        updateControl(robotPose, clock.getAsLong(), params);
    }

    private void updateControl(Pose robotPose, long now, AimOffsets offsets) {
        aimAtHive(robotPose, offsets);

        double target = mode == Mode.TRACK_HIVE ? hiveAimDegrees
                : mode == Mode.HOLD_ANGLE ? holdDegrees : Double.NaN;
        double error = wrapDegrees(target - angleDegrees);
        if (!Double.isFinite(error)) {
            clearTarget();
            applyPower(0);
            return;
        }
        // A rejected ADC sample is not a stationary turret. Keep the last command
        // and timestamp so the next derivative spans the entire measurement gap.
        // Invalid readings and the rejection timeout take the stop path above.
        if (sampleRejected) {
            applyPower(hasPrevious ? power : 0.0);
            return;
        }
        double hysteresis = params.feedbackHysteresisDegrees;
        double tolerance = params.toleranceDegrees;
        double finishTolerance = Double.isFinite(hysteresis) && hysteresis > 0.0
                ? Math.max(0.0, tolerance - hysteresis) : tolerance;
        // Preserve the chosen path through +/-180 degrees when encoder noise
        // makes the two paths nearly equal. A new target clears hasPrevious.
        double controlError = error;
        if (hasPrevious && Math.abs(error) >= 180.0 - HALF_TURN_HYSTERESIS_DEGREES
                && Math.abs(previousError) >= 180.0 - HALF_TURN_HYSTERESIS_DEGREES
                && error * previousError < 0.0) {
            controlError += Math.copySign(360.0, previousError);
        }
        double seconds = hasPrevious ? (now - previousNanos) * 1e-9 : 0.0;
        double targetRate = 0.0;
        if (seconds > 0.0) {
            targetRate = wrapDegrees(target - previousTarget) / seconds;
            double rate = wrapDegrees(controlError - previousError) / seconds;
            // Damping must see a small signed change through either angular boundary.
            double alpha = params.encoderMaxRateDegPerSec > 0.0
                    ? seconds / (DERIVATIVE_FILTER_SECONDS + seconds) : 1.0;
            filteredErrorRate += alpha * (rate - filteredErrorRate);
        }
        previousTarget = target;
        previousError = controlError;
        previousNanos = now;
        targetDegrees = target;
        errorDegrees = error;

        double distance = Math.abs(error);
        feedbackActive = distance > (feedbackActive ? finishTolerance : tolerance);
        double command = params.kV * targetRate;
        if (feedbackActive) {
            double feedback = params.kP * controlError + params.kD * filteredErrorRate
                    + params.kS * Math.signum(controlError);
            // Derivative spikes from analog noise or backlash must not reverse CRServos
            // away from a target they have not reached yet (0 power already brakes MK2s).
            if ((params.kP > 0.0 || params.kS > 0.0) && feedback * controlError < 0.0) {
                feedback = 0.0;
            }
            command += feedback;
        }
        applyPower(limitPowerAcceleration(command, seconds));
        hasPrevious = true;
    }

    private double limitPowerAcceleration(double requested, double seconds) {
        if (!Double.isFinite(requested) || requested == 0.0) {
            return 0.0;
        }
        double accel = params.maxPowerAccelPerSec;
        if (!Double.isFinite(accel) || accel <= 0.0) {
            return requested;
        }
        double stepSeconds = seconds > 0.0
                ? Math.min(MAX_ACCEL_STEP_SECONDS, seconds) : DEFAULT_ACCEL_STEP_SECONDS;
        double staticFloor = Double.isFinite(params.kS) && params.kS > 0.0 ? params.kS : 0.0;
        double absRequested = Math.abs(requested);
        if (power * requested > 0.0) {
            double absPower = Math.abs(power);
            if (absRequested <= absPower) {
                return requested;
            }
            double maxMag = Math.max(absPower, staticFloor) + accel * stepSeconds;
            return absRequested > maxMag ? Math.copySign(maxMag, requested) : requested;
        }
        double maxMag = staticFloor + accel * stepSeconds;
        return absRequested > maxMag ? Math.copySign(maxMag, requested) : requested;
    }

    private void aimAtHive(Pose robot, AimOffsets offsets) {
        double forward = offsets.forwardOffsetInches;
        double left = offsets.leftOffsetInches;
        double trim = offsets.aimTrimDegrees;
        if (robot == null || !Double.isFinite(robot.x()) || !Double.isFinite(robot.y())
                || !Double.isFinite(robot.heading()) || !Double.isFinite(forward)
                || !Double.isFinite(left) || !Double.isFinite(trim)) {
            hiveAimDegrees = Double.NaN;
            return;
        }

        int nextHiveSide;
        // Unknown alliance uses the robot's half of the field.
        if (alliance == Alliance.RED) {
            nextHiveSide = -1;
        } else if (alliance == Alliance.BLUE) {
            nextHiveSide = 1;
        } else {
            if (RED_BOTTOM == null || RED_TOP == null || BLUE_BOTTOM == null || BLUE_TOP == null) {
                hiveAimDegrees = Double.NaN;
                return;
            }
            double hiveMidX = 0.25 * (RED_BOTTOM.x + RED_TOP.x + BLUE_BOTTOM.x + BLUE_TOP.x);
            if (!Double.isFinite(hiveMidX)) {
                hiveAimDegrees = Double.NaN;
                return;
            }
            nextHiveSide = sideOf(robot.x(), hiveMidX, hiveSide);
        }

        HivePosition bottom = nextHiveSide < 0 ? RED_BOTTOM : BLUE_BOTTOM;
        HivePosition top = nextHiveSide < 0 ? RED_TOP : BLUE_TOP;
        int nextCellSide;
        if (raisedCell == Cell.AUDIENCE) {
            nextCellSide = -1;
        } else if (raisedCell == Cell.FAR) {
            nextCellSide = 1;
        } else {
            if (bottom == null || top == null) {
                hiveAimDegrees = Double.NaN;
                return;
            }
            double cellMidY = 0.5 * (bottom.y + top.y);
            if (!Double.isFinite(cellMidY)) {
                hiveAimDegrees = Double.NaN;
                return;
            }
            nextCellSide = sideOf(robot.y(), cellMidY, cellSide);
        }

        HivePosition target = nextCellSide < 0 ? bottom : top;
        if (target == null) {
            hiveAimDegrees = Double.NaN;
            return;
        }
        double nextX = target.x;
        double nextY = target.y;
        if (!Double.isFinite(nextX) || !Double.isFinite(nextY)) {
            hiveAimDegrees = Double.NaN;
            return;
        }

        // Target switches must not count as motion.
        if (nextHiveSide != hiveSide || nextCellSide != cellSide) resetControlHistory();
        hiveSide = nextHiveSide;
        cellSide = nextCellSide;
        targetX = nextX;
        targetY = nextY;

        double heading = robot.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double turretX = robot.x() + forward * cos - left * sin;
        double turretY = robot.y() + forward * sin + left * cos;
        double dx = targetX - turretX;
        double dy = targetY - turretY;
        distanceInches = Math.hypot(dx, dy);
        hiveAimDegrees = wrapDegrees(
                Math.toDegrees(Math.atan2(dy, dx) - heading) + trim);
    }

    private static int sideOf(double coordinate, double center, int previous) {
        double hysteresis = Double.isFinite(sideHysteresisInches) && sideHysteresisInches > 0.0
                ? sideHysteresisInches : 0.0;
        if (previous == 0) return coordinate < center ? -1 : 1;
        if (coordinate < center - hysteresis) return -1;
        if (coordinate > center + hysteresis) return 1;
        return previous;
    }

    private double sampleAngleDegrees(long now) {
        double candidate = readRawAngle();
        double rate = params.encoderMaxRateDegPerSec;
        double elapsed = Math.max(0.0, (now - acceptedEncoderNanos) * 1e-9);
        // A persistent spike must not become plausible just because time passes.
        if (sampleRejected) elapsed = Math.min(elapsed, ENCODER_TIMEOUT_SECONDS);
        sampleRejected = Double.isFinite(candidate) && Double.isFinite(acceptedEncoderDegrees)
                && Double.isFinite(rate) && rate > 0.0
                && Math.abs(wrapDegrees(candidate - acceptedEncoderDegrees))
                        > rate * elapsed + ENCODER_JUMP_MARGIN_DEGREES;
        if (sampleRejected) {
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

    /** Converts a nominal 3.3 V encoder reading. Use the Params overload for calibrated turrets. */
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
        filteredErrorRate = 0.0;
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
