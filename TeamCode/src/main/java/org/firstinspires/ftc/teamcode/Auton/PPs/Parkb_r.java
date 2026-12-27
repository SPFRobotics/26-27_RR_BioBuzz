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

@Autonomous(name = "Backwards ParkR", group = "Redton")
public class Parkb_r extends LinearOpMode {

    private Follower follower;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    // Blue park rotated 180 degrees: (x, y, heading) -> (144 - x, 144 - y, heading + 180).
    private final Pose path1  = poseFactory.of(15.686, 96.7562, 270);
    public static final Pose START = poseFactory.of(11.1093, 81.196, 270);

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
            AutoCache.save(follower.pose(), AutoCache.Alliance.RED);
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
