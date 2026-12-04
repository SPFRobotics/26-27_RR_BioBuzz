package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache;

@Autonomous(name = "R- 3Tip Robot Preload First", group = "Redton", preselectTeleOp = "TeleOp")
public final class RedCamThreeTipRobotPreloadFirst extends Cam_3_Tip_Robot_Preload_First {
    public RedCamThreeTipRobotPreloadFirst() {
        super(BiobuzzField.redFromBlue(), AutoCache.Alliance.RED);
    }
}
