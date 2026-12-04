package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache;

@Autonomous(name = "R- TwoTip Confirmed", group = "Redton", preselectTeleOp = "TeleOp")
public final class RedCamTwoTipConfirmed extends Cam_2tip_confimed {
    public RedCamTwoTipConfirmed() {
        super(BiobuzzField.redFromBlue(), AutoCache.Alliance.RED);
    }
}
