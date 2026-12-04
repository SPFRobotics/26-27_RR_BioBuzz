package org.firstinspires.ftc.teamcode.Utilities;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

import java.util.function.Supplier;

public final class OdomAim {
    public static final class Config {
        public double turnGain = 0.02;
        public double maxTurnPower = 0.30;
        public double toleranceDegrees = 1.5;

        // Robot-relative direction the fixed launcher fires (+left, 0 = front, -90 = right).
        public double shooterAngleDegrees = -90.0;
        // Rear-mounted launcher offset from robot center, matching the v1/v2 chassis layout.
        public double forwardOffsetInches = Turret.POLLEN.forwardOffsetInches;
        public double leftOffsetInches = 0.0;
        public double aimTrimDegrees = 0.0;

        // Pedro field inches; hives pivot at y = 72.
        public double hiveOffsetInches = Turret.hiveOffsetInches;
        public double cellAimOffsetInches = Turret.cellAimOffsetInches;
        public double sideHysteresisInches = Turret.sideHysteresisInches;
    }

    public enum Cell { AUDIENCE, FAR }

    public enum Status {
        NO_POSE, INVALID_POSE, NO_TARGET, TRACKING, ALIGNED
    }

    public static final class AimResult {
        public final Status status;
        public final Alliance targetAlliance;
        public final Cell targetCell;
        public final double targetX, targetY;
        public final double distanceInches;
        // Positive error/turn is counterclockwise, matching Pedro manual().
        public final double errorDegrees, turnPower;

        private AimResult(Status status, Alliance targetAlliance, Cell targetCell,
                          double targetX, double targetY, double distanceInches,
                          double errorDegrees, double turnPower) {
            this.status = status;
            this.targetAlliance = targetAlliance;
            this.targetCell = targetCell;
            this.targetX = targetX;
            this.targetY = targetY;
            this.distanceInches = distanceInches;
            this.errorDegrees = errorDegrees;
            this.turnPower = turnPower;
        }

        public boolean hasTarget() {
            return status == Status.TRACKING || status == Status.ALIGNED;
        }

        public boolean isAligned() {
            return status == Status.ALIGNED;
        }
    }

    private static final double FIELD_CENTER = 72.0;
    private static final double MIN_TARGET_DISTANCE_INCHES = 1e-6;

    private final Supplier<Pose> poseSupplier;
    private final Config config;
    private final Alliance alliance;
    private int hiveSide;
    private int cellSide;
    private Cell raisedCell;
    private AimResult result = empty(Status.NO_POSE);

    public OdomAim(Alliance alliance) {
        this(null, new Config(), alliance);
    }

    public OdomAim(Config config, Alliance alliance) {
        this(null, config, alliance);
    }

    public OdomAim(Supplier<Pose> poseSupplier, Alliance alliance) {
        this(poseSupplier, new Config(), alliance);
    }

    public OdomAim(Supplier<Pose> poseSupplier, Config config, Alliance alliance) {
        validate(config);
        this.poseSupplier = poseSupplier;
        this.config = config;
        this.alliance = alliance != null ? alliance : Alliance.UNKNOWN;
    }

    /** Aim at the specified raised cell, or pass null to aim at the cell on the robot's side. */
    public void setRaisedCell(Cell raisedCell) {
        this.raisedCell = raisedCell;
    }

    public Cell getRaisedCell() {
        return raisedCell;
    }

    public AimResult update() {
        if (poseSupplier == null) {
            return result = empty(Status.NO_POSE);
        }
        return update(poseSupplier.get());
    }

    public AimResult update(Pose robotPose) {
        if (robotPose == null) {
            return result = empty(Status.NO_POSE);
        }
        double x = robotPose.x();
        double y = robotPose.y();
        double heading = robotPose.heading();
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            return result = empty(Status.INVALID_POSE);
        }

        // Unknown alliance uses the robot's half of the field.
        hiveSide = alliance == Alliance.RED ? -1
                : alliance == Alliance.BLUE ? 1 : sideOf(x, hiveSide);
        cellSide = raisedCell == null ? sideOf(y, cellSide)
                : raisedCell == Cell.AUDIENCE ? -1 : 1;

        Alliance targetAlliance = hiveSide < 0 ? Alliance.RED : Alliance.BLUE;
        Cell targetCell = cellSide < 0 ? Cell.AUDIENCE : Cell.FAR;
        double targetX = FIELD_CENTER + hiveSide * config.hiveOffsetInches;
        double targetY = FIELD_CENTER + cellSide * config.cellAimOffsetInches;

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double originX = x + config.forwardOffsetInches * cos - config.leftOffsetInches * sin;
        double originY = y + config.forwardOffsetInches * sin + config.leftOffsetInches * cos;
        double dx = targetX - originX;
        double dy = targetY - originY;
        double distance = Math.hypot(dx, dy);
        if (!Double.isFinite(distance) || distance <= MIN_TARGET_DISTANCE_INCHES) {
            return result = new AimResult(Status.NO_TARGET, targetAlliance, targetCell,
                    targetX, targetY, distance, 0, 0);
        }

        double error = wrapDegrees(Math.toDegrees(Math.atan2(dy, dx) - heading)
                - config.shooterAngleDegrees + config.aimTrimDegrees);
        boolean aligned = Math.abs(error) <= config.toleranceDegrees;
        double turn = aligned ? 0 : Math.max(-config.maxTurnPower,
                Math.min(config.maxTurnPower, error * config.turnGain));
        if (!Double.isFinite(turn)) {
            return result = new AimResult(Status.NO_TARGET, targetAlliance, targetCell,
                    targetX, targetY, distance, 0, 0);
        }

        return result = new AimResult(aligned ? Status.ALIGNED : Status.TRACKING,
                targetAlliance, targetCell, targetX, targetY, distance, error, turn);
    }

    /** Apply precision scaling to either manual turn or hold-to-aim. */
    public double driveTurn(boolean held, double manualTurn, double driveScale) {
        return (held ? result.turnPower : manualTurn) * driveScale;
    }

    public AimResult getResult() {
        return result;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public void reset() {
        hiveSide = 0;
        cellSide = 0;
        result = empty(Status.NO_POSE);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Odom aim", result.status);
        telemetry.addData("Aim alliance", alliance == Alliance.UNKNOWN
                ? "Nearest hive (no cached alliance)" : alliance);
        if (result.targetCell == null) {
            telemetry.addData("Aim target", "None");
        } else {
            telemetry.addData("Aim target", "%s hive, %s cell (%.1f, %.1f) %.1f in",
                    result.targetAlliance == Alliance.RED ? "Red" : "Blue",
                    result.targetCell == Cell.AUDIENCE ? "audience" : "far",
                    result.targetX, result.targetY, result.distanceInches);
        }
        telemetry.addData("Aim error (deg, +left)", "%.1f", result.errorDegrees);
        telemetry.addData("Aim turn", "%.2f", result.turnPower);
    }

    private int sideOf(double coordinate, int previous) {
        if (previous == 0) return coordinate < FIELD_CENTER ? -1 : 1;
        if (coordinate < FIELD_CENTER - config.sideHysteresisInches) return -1;
        if (coordinate > FIELD_CENTER + config.sideHysteresisInches) return 1;
        return previous;
    }

    /** Wraps to (-180, 180]. */
    static double wrapDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) return wrapped - 360.0;
        if (wrapped <= -180.0) return wrapped + 360.0;
        return wrapped;
    }

    private static AimResult empty(Status status) {
        return new AimResult(status, Alliance.UNKNOWN, null,
                Double.NaN, Double.NaN, Double.NaN, 0, 0);
    }

    private static void validate(Config c) {
        if (c == null
                || !Double.isFinite(c.turnGain) || c.turnGain < 0
                || !Double.isFinite(c.maxTurnPower) || c.maxTurnPower < 0 || c.maxTurnPower > 1
                || !Double.isFinite(c.toleranceDegrees) || c.toleranceDegrees < 0
                || !Double.isFinite(c.shooterAngleDegrees)
                || !Double.isFinite(c.forwardOffsetInches)
                || !Double.isFinite(c.leftOffsetInches)
                || !Double.isFinite(c.aimTrimDegrees)
                || !Double.isFinite(c.hiveOffsetInches) || c.hiveOffsetInches < 0
                || !Double.isFinite(c.cellAimOffsetInches) || c.cellAimOffsetInches < 0
                || !Double.isFinite(c.sideHysteresisInches) || c.sideHysteresisInches < 0) {
            throw new IllegalArgumentException("Invalid odometry aiming configuration");
        }
    }
}
