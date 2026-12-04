package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Utilities.AutoCache;

@Disabled
@Autonomous(name = "R- Itkan", group = "Redton", preselectTeleOp = "TeleOp")
public final class RedItkan extends Itkan {
    public RedItkan() {
        super(BiobuzzField.redFromBlue(), AutoCache.Alliance.RED);
    }
}
