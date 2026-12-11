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
        // Raw Axon analog voltage (0..3.3 V) when pointing at homeAngleDegrees.
        public double homeVoltage = 0.0;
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

        public Params(String name, double forwardOffsetInches, double leftOffsetInches) {
            this.name = name;
            this.forwardOffsetInches = forwardOffsetInches;
            this.leftOffsetInches = leftOffsetInches;
        }
    }

    public static Params NECTAR = new Params("Nectar", -4.51, 4.19);
    public static Params POLLEN = new Params("Pollen", -4.51, -4.25);

    public static final String NECTAR_ENCODER_PORT = "NectarServoE";
    public static final String POLLEN_ENCODER_PORT = "PollenServoE";

    // Pedro field inches; hives pivot at y = 72.
    public static double hiveOffsetInches = 12.75;
    // Plan-view distance to the raised opening's area centroid, measured on the front
    // face of the am-5866 goal rib in Field3d_20262027FTCFieldV1 (inches).
    public static double cellAimOffsetInches = 16.45;
    public static double sideHysteresisInches = 3.0;

    private static final double FIELD_CENTER = 72.0;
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
    private double targetDegrees = Double.NaN;
    private double errorDegrees = Double.NaN;
    private double power;
    private boolean hasPrevious;
    private double previousTarget;
    private double previousError;
    private long previousNanos;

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
        angleDegrees = readAngle();
    }

    /** Capture the current valid analog voltage as physical home (homeAngleDegrees). */
    public boolean zero() {
        double voltage = readVoltage.getAsDouble();
        lastEncoderVoltage = voltage;
        if (!validVoltage(voltage)) {
            return false;
        }
        params.homeVoltage = clampVoltage(voltage);
        angleDegrees = voltageToAngleDegrees(voltage, params.homeVoltage,
                params.homeAngleDegrees, params.encoderReversed);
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
        angleDegrees = readAngle();
        aimAtHive(robotPose);

        double target = mode == Mode.TRACK_HIVE ? hiveAimDegrees
                : mode == Mode.HOLD_ANGLE ? holdDegrees : Double.NaN;
        double error = wrapDegrees(target - angleDegrees);
        if (!Double.isFinite(error)) {
            clearTarget();
            applyPower(0);
            return;
        }

        double seconds = (now - previousNanos) * 1e-9;
        double targetRate = 0.0;
        double errorRate = 0.0;
        if (hasPrevious && seconds > 0.0) {
            targetRate = wrapDegrees(target - previousTarget) / seconds;
            errorRate = wrapDegrees(error - previousError) / seconds;
        }
        previousTarget = target;
        previousError = error;
        previousNanos = now;
        hasPrevious = true;
        targetDegrees = target;
        errorDegrees = error;
        // Keep feedforward active inside the aiming tolerance.
        double command = params.kV * targetRate;
        if (Math.abs(error) > params.toleranceDegrees) {
            command += params.kP * error + params.kD * errorRate + params.kS * Math.signum(error);
        }
        applyPower(command);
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
        if (hiveSide != previousHive || cellSide != previousCell) hasPrevious = false;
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

    private double readAngle() {
        double voltage = readVoltage.getAsDouble();
        lastEncoderVoltage = voltage;
        return voltageToAngleDegrees(voltage, params.homeVoltage,
                params.homeAngleDegrees, params.encoderReversed);
    }

    public static boolean validVoltage(double voltage) {
        return Double.isFinite(voltage)
                && voltage >= -ENCODER_VOLTAGE_MARGIN
                && voltage <= ENCODER_MAX_VOLTAGE + ENCODER_VOLTAGE_MARGIN;
    }

    private static double clampVoltage(double voltage) {
        return Math.max(0.0, Math.min(ENCODER_MAX_VOLTAGE, voltage));
    }

    /** Converts a 1:1 Axon analog encoder reading (0..3.3 V) to wrapped degrees in (-180, 180]. */
    public static double voltageToAngleDegrees(double voltage, double homeVoltage,
                                               double homeAngleDegrees, boolean reversed) {
        if (!validVoltage(voltage) || !validVoltage(homeVoltage)
                || !Double.isFinite(homeAngleDegrees)) {
            return Double.NaN;
        }
        double turns = (clampVoltage(voltage) - clampVoltage(homeVoltage)) / ENCODER_MAX_VOLTAGE;
        return wrapDegrees(homeAngleDegrees + (reversed ? -360.0 : 360.0) * turns);
    }

    private void clearTarget() {
        targetDegrees = Double.NaN;
        errorDegrees = Double.NaN;
        hasPrevious = false;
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
        telemetry.addData(name, !validVoltage(lastEncoderVoltage) ? "Invalid encoder"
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
