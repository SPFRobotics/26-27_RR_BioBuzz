package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.TurretPair;

/** Temporary Dashboard overrides for TeleOpOnePlayer. Never writes the shared turret settings. */
@Config
public final class TurretOffsetTuner {
    public static volatile boolean enabled;
    public static Turret.AimOffsets NECTAR = new Turret.AimOffsets();
    public static Turret.AimOffsets POLLEN = new Turret.AimOffsets();

    private final FtcDashboard dashboard;
    private double nextReportTime;
    private boolean reporting;

    TurretOffsetTuner(FtcDashboard dashboard) {
        this.dashboard = dashboard;
        enabled = false;
        // Dashboard holds references to these objects, so update their fields in place.
        NECTAR.copyFrom(Turret.NECTAR);
        POLLEN.copyFrom(Turret.POLLEN);
        if (dashboard != null) dashboard.updateConfig();
    }

    void update(TurretPair turrets, Pose pose, boolean tracking, double now, Telemetry telemetry) {
        if (!enabled) {
            turrets.update(pose);
            if (reporting) {
                dashboard.clearTelemetry();
                reporting = false;
            }
            return;
        }

        turrets.update(pose, NECTAR, POLLEN);
        telemetry.addLine(tracking ? "Live turret offsets ON" : "Live offsets ON | R3 to track");
        if (dashboard == null || now < nextReportTime) return;
        nextReportTime = now + 0.1;
        reporting = true;
        Telemetry report = dashboard.getTelemetry();
        report.addData("Tracking", tracking);
        report.addData("Robot pose", pose);
        turrets.addAimTelemetry(report);
        report.update();
    }
}
