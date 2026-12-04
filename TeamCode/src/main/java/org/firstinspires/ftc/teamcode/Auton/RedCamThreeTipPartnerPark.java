package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache;

@Autonomous(name = "R- 3Tip Partner Park", group = "Redton", preselectTeleOp = "TeleOp")
public final class RedCamThreeTipPartnerPark extends Cam_3Tip_If_partner_has_park {
    public RedCamThreeTipPartnerPark() {
        super(BiobuzzField.redFromBlue(), AutoCache.Alliance.RED);
    }
}
