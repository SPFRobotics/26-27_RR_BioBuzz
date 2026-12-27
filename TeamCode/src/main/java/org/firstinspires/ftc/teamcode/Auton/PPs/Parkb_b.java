package org.firstinspires.ftc.teamcode.Auton.PPs;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystems.Transfer.TransferConfig;
import org.firstinspires.ftc.teamcode.Utilities.AutoCache;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Backwards ParkB", group = "Blueton")
public class Parkb_b extends LinearOpMode {

    private Follower follower;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose path1 = poseFactory.of(128.314, 47.2438, 90);
    public static final Pose START = poseFactory.of(132.8907, 62.804, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Servo nectarGate = hardwareMap.tryGet(Servo.class, "nectarGate");
        if (nectarGate != null) {
            nectarGate.setPosition(TransferConfig.nectarClose);
        }
        AutoCache.clear();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            AutoCache.save(follower.pose(), AutoCache.Alliance.BLUE);
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(START, path1).constant(path1);
    }
}
