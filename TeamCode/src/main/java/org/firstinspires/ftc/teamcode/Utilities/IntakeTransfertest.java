package org.firstinspires.ftc.teamcode.Utilities;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;

@Utility
public class IntakeTransfertest extends OpMode {

    Intake intake;

    Transfer transfer;
    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        transfer.pollenClose();
        transfer.nectarClose();
    }

    @Override
    public void loop() {

        intake.intake();
        transfer.on();

        if (gamepad1.left_bumper) {
            transfer.pollenOpen();
        } else {
            transfer.pollenClose();
        }

        if (gamepad1.right_bumper) {
            transfer.nectarOpen();
        } else {
            transfer.nectarClose();
        }
    }
}
