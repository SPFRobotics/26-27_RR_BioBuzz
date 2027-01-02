package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache;

@Autonomous(name = "Test Auto", group = "Blueton", preselectTeleOp = "TeleOp")
public class testAuto extends LinearOpMode {
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(89.8739, 132.3744, 0);

    @Override
    public void runOpMode() {
        AutoCache.clear();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        AutoCache.save(start, AutoCache.Alliance.BLUE);
    }
}
