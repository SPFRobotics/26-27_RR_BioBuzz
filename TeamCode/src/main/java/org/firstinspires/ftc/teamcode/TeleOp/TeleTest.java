package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;

@TeleOp(name = "teletest", group = "TeleOp")
public class TeleTest extends OpMode {
    private Intake intake;
    private Transfer transfer;
    private boolean intakeEnabled;
    private boolean transferEnabled;
    private boolean nectarOpen;
    private boolean pollenOpen;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        resetMechanisms();

    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean reverse = gamepad1.dpad_down;
        if (gamepad1.xWasPressed() && !reverse) {
            intakeEnabled = !intakeEnabled;
        }
        if (gamepad1.yWasPressed() && !reverse) {
            transferEnabled = !transferEnabled;
        }

        if (reverse) {
            intake.setPower(-1);
            transfer.setPower(-1);
        } else {
            if (intakeEnabled) intake.intake();
            else intake.stop();
            if (transferEnabled) transfer.on();
            else transfer.off();
        }

        if (gamepad1.leftBumperWasPressed()) {
            nectarOpen = !nectarOpen;
            if (nectarOpen) transfer.nectarOpen();
            else transfer.nectarClose();
        }
        if (gamepad1.rightBumperWasPressed()) {
            pollenOpen = !pollenOpen;
            if (pollenOpen) transfer.pollenOpen();
            else transfer.pollenClose();
        }


    }

    @Override
    public void stop() {
        resetMechanisms();
    }

    private void resetMechanisms() {
        intakeEnabled = false;
        transferEnabled = false;
        nectarOpen = false;
        pollenOpen = false;
        intake.stop();
        transfer.off();
        transfer.nectarClose();
        transfer.pollenClose();
    }
}
