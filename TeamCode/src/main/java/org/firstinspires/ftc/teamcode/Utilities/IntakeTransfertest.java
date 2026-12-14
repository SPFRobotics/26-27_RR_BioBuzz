package org.firstinspires.ftc.teamcode.Utilities;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;

@Utility
public class IntakeTransfertest extends OpMode {

    Intake intake;

    DcMotor transfer;
    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    @Override
    public void loop() {

        intake.intake();
        transfer.setPower(1);

    }
}
