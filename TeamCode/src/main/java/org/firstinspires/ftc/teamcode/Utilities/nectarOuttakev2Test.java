package org.firstinspires.ftc.teamcode.Utilities;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.FlywheelNectar;

@Config
@TeleOp(name = "NectarOuttakeTest")
public class nectarOuttakev2Test extends OpMode {
    public static double targetRPM = 3525;

    private FlywheelNectar nectar;

    @Override
    public void init() {
        nectar = new FlywheelNectar(hardwareMap);
    }

    @Override
    public void loop() {
        if (Double.isFinite(targetRPM)) {
            nectar.runAtRPM(targetRPM);
        } else {
            nectar.stop();
        }
        nectar.update();

        telemetry.addData("Nectar Target RPM", nectar.getTargetRPM());
        telemetry.addData("Nectar RPM", nectar.getRPM());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (nectar != null) {
            nectar.stop();
        }
    }
}
