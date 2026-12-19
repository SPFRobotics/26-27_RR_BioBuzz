package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

/** Dashboard-only dual turret positioning test: type a robot pose to aim both turrets at the goal. */
@Config
@Utility(name = "Dual Turret Aim Test")
public class DualTurretAimTest extends OpMode {
    public enum CellTarget { AUTO, AUDIENCE, FAR }

    // Master switch (starts false for safety) and per-turret enables.
    public static volatile boolean enabled = false;
    public static volatile boolean enableNectar = true;
    public static volatile boolean enablePollen = true;

    // Robot pose in Pedro field inches (0..144) and heading in degrees (0 = +X, +90 = +Y).
    public static volatile double robotX = 100.0;
    public static volatile double robotY = 110.0;
    public static volatile double robotHeadingDeg = 0.0;

    // Goal selection (UNKNOWN picks the hive on the robot's half; AUTO picks the cell on the robot's side).
    public static volatile Alliance alliance = Alliance.BLUE;
    public static volatile CellTarget cellTarget = CellTarget.AUTO;

    // Flip either checkbox in Dashboard (in INIT or running) to stop and zero that turret to homeAngleDegrees.
    public static volatile boolean zeroNectarToggle = false;
    public static volatile boolean zeroPollenToggle = false;

    private AnalogInput nectarEncoder;
    private CRServo nectarServo1;
    private CRServo nectarServo2;
    private AnalogInput pollenEncoder;
    private CRServo pollenServo1;
    private CRServo pollenServo2;

    private Turret nectar;
    private Turret pollen;
    private Alliance activeAlliance;

    private boolean lastZeroNectar;
    private boolean lastZeroPollen;
    private double lastRobotX = Double.NaN;
    private double lastRobotY = Double.NaN;
    private double lastRobotHeadingDeg = Double.NaN;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        enabled = false;
        lastZeroNectar = zeroNectarToggle;
        lastZeroPollen = zeroPollenToggle;
        lastRobotX = Double.NaN;
        lastRobotY = Double.NaN;
        lastRobotHeadingDeg = Double.NaN;

        nectarEncoder = hardwareMap.get(AnalogInput.class, Turret.NECTAR_ENCODER_PORT);
        nectarServo1 = hardwareMap.get(CRServo.class, "nectarTurret1");
        nectarServo2 = hardwareMap.get(CRServo.class, "nectarTurret2");

        pollenEncoder = hardwareMap.get(AnalogInput.class, Turret.POLLEN_ENCODER_PORT);
        pollenServo1 = hardwareMap.get(CRServo.class, "pollenTurret1");
        pollenServo2 = hardwareMap.get(CRServo.class, "pollenTurret2");

        rebuildTurrets(alliance);
    }

    @Override
    public void init_loop() {
        syncAlliance();
        double x = robotX;
        double y = robotY;
        double headingDeg = robotHeadingDeg;
        Pose pose = buildPose(x, y, headingDeg);

        boolean zeroNectar = consumeZeroNectar();
        boolean zeroPollen = consumeZeroPollen();
        String nectarStatus = updateInitTurret(nectar, zeroNectar, pose);
        String pollenStatus = updateInitTurret(pollen, zeroPollen, pose);

        sendTelemetry(nectarStatus, pollenStatus, x, y, headingDeg, pose);
    }

    @Override
    public void loop() {
        syncAlliance();
        double x = robotX;
        double y = robotY;
        double headingDeg = robotHeadingDeg;
        Pose pose = buildPose(x, y, headingDeg);
        Turret.Cell cell = resolveCell(cellTarget);

        boolean poseChanged = Double.compare(x, lastRobotX) != 0
                || Double.compare(y, lastRobotY) != 0
                || Double.compare(headingDeg, lastRobotHeadingDeg) != 0;
        lastRobotX = x;
        lastRobotY = y;
        lastRobotHeadingDeg = headingDeg;

        boolean zeroNectar = consumeZeroNectar();
        boolean zeroPollen = consumeZeroPollen();
        if (zeroNectar || zeroPollen) {
            enabled = false;
        }

        boolean runNectar = enabled && enableNectar;
        boolean runPollen = enabled && enablePollen;
        String nectarStatus = updateTurret(nectar, runNectar, zeroNectar, poseChanged, cell, pose);
        String pollenStatus = updateTurret(pollen, runPollen, zeroPollen, poseChanged, cell, pose);

        sendTelemetry(nectarStatus, pollenStatus, x, y, headingDeg, pose);
    }

    private void syncAlliance() {
        Alliance requested = alliance != null ? alliance : Alliance.UNKNOWN;
        if (requested != activeAlliance) {
            rebuildTurrets(requested);
        }
    }

    private void rebuildTurrets(Alliance selected) {
        activeAlliance = selected != null ? selected : Alliance.UNKNOWN;
        nectar = new Turret(
                Turret.NECTAR,
                activeAlliance,
                nectarEncoder::getVoltage,
                nectarServo1::setPower,
                nectarServo2::setPower,
                System::nanoTime);
        pollen = new Turret(
                Turret.POLLEN,
                activeAlliance,
                pollenEncoder::getVoltage,
                pollenServo1::setPower,
                pollenServo2::setPower,
                System::nanoTime);
    }

    private static Pose buildPose(double x, double y, double headingDeg) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingDeg)) {
            return null;
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static Turret.Cell resolveCell(CellTarget target) {
        if (target == CellTarget.AUDIENCE) return Turret.Cell.AUDIENCE;
        if (target == CellTarget.FAR) return Turret.Cell.FAR;
        return null;
    }

    private boolean consumeZeroNectar() {
        boolean current = zeroNectarToggle;
        boolean changed = current != lastZeroNectar;
        lastZeroNectar = current;
        return changed;
    }

    private boolean consumeZeroPollen() {
        boolean current = zeroPollenToggle;
        boolean changed = current != lastZeroPollen;
        lastZeroPollen = current;
        return changed;
    }

    private static String updateInitTurret(Turret turret, boolean zeroed, Pose pose) {
        if (zeroed) {
            return turret.zero() ? "Init (zeroed)" : "Invalid encoder";
        }
        turret.update(pose);
        return Double.isFinite(turret.getAngleDegrees()) ? "Init (idle)" : "Invalid encoder";
    }

    private static String updateTurret(Turret turret, boolean run, boolean zeroed,
                                       boolean poseChanged, Turret.Cell cell, Pose pose) {
        if (zeroed) {
            turret.stop();
            return turret.zero() ? "Zeroed (idle)" : "Invalid encoder";
        }
        if (run && pose != null) {
            if (poseChanged) {
                turret.stop();
            }
            turret.trackHive(cell);
            turret.update(pose);
            return !Double.isFinite(turret.getAngleDegrees()) ? "Invalid encoder"
                    : turret.isAimed() ? "Aimed" : "Turning";
        }
        turret.stop();
        turret.update(pose);
        if (pose == null) return "Invalid coordinate";
        return Double.isFinite(turret.getAngleDegrees()) ? "Idle" : "Invalid encoder";
    }

    private void sendTelemetry(String nectarStatus, String pollenStatus,
                               double x, double y, double headingDeg, Pose pose) {
        telemetry.addLine("Dashboard: set robotX/Y/HeadingDeg, alliance & cellTarget; check enabled to aim both.");
        telemetry.addLine("Edit offsets/trim/gains live under Turret.NECTAR and Turret.POLLEN.");
        telemetry.addData("enabled", enabled);
        telemetry.addData("Pose (x, y, deg)", pose != null
                ? String.format("(%.2f, %.2f) @ %.1f deg", x, y, headingDeg)
                : "Invalid coordinate");
        telemetry.addData("Goal (x, y)", Double.isFinite(nectar.getTargetX())
                ? String.format("(%.2f, %.2f) [%s, %s]",
                        nectar.getTargetX(), nectar.getTargetY(), activeAlliance,
                        cellTarget != null ? cellTarget : CellTarget.AUTO)
                : "none");

        addTurretTelemetry("nectar", nectar, Turret.NECTAR, nectarStatus, pose);
        addTurretTelemetry("pollen", pollen, Turret.POLLEN, pollenStatus, pose);
        nectar.addTelemetry(telemetry);
        pollen.addTelemetry(telemetry);
        telemetry.update();
    }

    private void addTurretTelemetry(String prefix, Turret turret, Turret.Params params,
                                    String status, Pose pose) {
        double angle = turret.getAngleDegrees();
        double target = turret.getTargetAngleDegrees();
        double error = turret.getErrorDegrees();
        telemetry.addData(prefix + "Status", status);
        if (pose != null) {
            double h = pose.heading();
            double tx = pose.x() + params.forwardOffsetInches * Math.cos(h)
                    - params.leftOffsetInches * Math.sin(h);
            double ty = pose.y() + params.forwardOffsetInches * Math.sin(h)
                    + params.leftOffsetInches * Math.cos(h);
            telemetry.addData(prefix + "Pivot (x, y)", String.format("(%.2f, %.2f)", tx, ty));
            if (!Double.isFinite(target)
                    && Double.isFinite(turret.getTargetX())
                    && Double.isFinite(turret.getTargetY())) {
                target = Turret.wrapDegrees(
                        Math.toDegrees(Math.atan2(turret.getTargetY() - ty, turret.getTargetX() - tx) - h)
                                + params.aimTrimDegrees);
                if (Double.isFinite(angle)) {
                    error = Turret.wrapDegrees(target - angle);
                }
            }
        }
        telemetry.addData(prefix + "AngleDeg", Double.isFinite(angle) ? angle : 0.0);
        telemetry.addData(prefix + "TargetDeg", Double.isFinite(target) ? target : 0.0);
        telemetry.addData(prefix + "ErrorDeg", Double.isFinite(error) ? error : 0.0);
        telemetry.addData(prefix + "Power", turret.getCommandedPower());
    }

    @Override
    public void stop() {
        enabled = false;
        if (nectar != null) nectar.stop();
        if (pollen != null) pollen.stop();
    }
}
