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
        telemetry.addLine("Toggle intake (X), transfer (Y), nectar (LB), pollen (RB)");
        telemetry.addLine("Hold D-pad Down to reverse both motors");
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean reverse = gamepad1.dpad_down;
        // Consume presses during reverse so they don't change what resumes on release.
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

        telemetry.addData("X / Square - Intake", reverse ? "Reverse" : intakeEnabled ? "On" : "Off");
        telemetry.addData("Y / Triangle - Transfer", reverse ? "Reverse" : transferEnabled ? "On" : "Off");
        telemetry.addData("LB / L1 - Nectar", nectarOpen ? "Open" : "Closed");
        telemetry.addData("RB / R1 - Pollen", pollenOpen ? "Open" : "Closed");
        telemetry.addLine("Hold D-pad Down to reverse both motors");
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
