package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache.Alliance;

public final class TurretPair {
    private final Turret nectar;
    private final Turret pollen;

    public TurretPair(HardwareMap hardwareMap, Alliance alliance) {
        nectar = Turret.nectar(hardwareMap, Turret.NECTAR_ENCODER_PORT, alliance);
        pollen = Turret.pollen(hardwareMap, Turret.POLLEN_ENCODER_PORT, alliance);
    }

    public void trackHive() {
        trackHive(null);
    }

    public void trackHive(Turret.Cell cell) {
        nectar.trackHive(cell);
        pollen.trackHive(cell);
    }

    public void update(Pose robotPose) {
        nectar.update(robotPose);
        pollen.update(robotPose);
    }

    public void addTelemetry(Telemetry telemetry) {
        nectar.addTelemetry(telemetry);
        pollen.addTelemetry(telemetry);
    }

    public void stop() {
        nectar.stop();
        pollen.stop();
    }
}
