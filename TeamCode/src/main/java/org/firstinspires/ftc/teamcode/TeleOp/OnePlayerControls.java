package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;

final class OnePlayerControls {
    enum Wheels { BOTH, NECTAR, POLLEN }

    private static final double REVERSE_PULSE_SECONDS = 0.1;
    private static final double BOTH_GATES_THRESHOLD = 0.5;

    private final Gamepad previous = new Gamepad();
    private double pulseEnd;
    private boolean nectarLatched;
    private boolean pollenLatched;
    private boolean triggerReady;

    boolean bothGates;
    boolean intakeEnabled;
    boolean transferEnabled;
    boolean rampDown;
    double reversePower;
    boolean flywheelsEnabled;
    Wheels wheels = Wheels.BOTH;
    boolean resetHeading;
    boolean tracking = true;
    Turret.Cell cell; // null selects the cell on the robot's side of the field.

    OnePlayerControls(Gamepad pad) {
        // A button already down at PLAY is not a new press.
        previous.copy(pad);
        triggerReady = pad.right_trigger < BOTH_GATES_THRESHOLD;
    }

    void update(Gamepad pad, double now) {
        resetHeading = pad.start && !previous.start;
        if (pad.right_stick_button && !previous.right_stick_button) tracking = !tracking;
        if (pad.left_stick_button && !previous.left_stick_button) {
            cell = cell == null ? Turret.Cell.AUDIENCE
                    : cell == Turret.Cell.AUDIENCE ? Turret.Cell.FAR : null;
        }

        if (pad.right_trigger < BOTH_GATES_THRESHOLD) triggerReady = true;
        bothGates = triggerReady && pad.right_trigger >= BOTH_GATES_THRESHOLD;
        // A temporary two-gate feed must not change what stays open on release.
        if (!bothGates) {
            if (pad.left_bumper && !previous.left_bumper) nectarLatched = !nectarLatched;
            if (pad.right_bumper && !previous.right_bumper) pollenLatched = !pollenLatched;
        }

        boolean wasReversing = reversePower != 0;
        if (pad.b && !previous.b) pulseEnd = now + REVERSE_PULSE_SECONDS;
        reversePower = pad.y ? -1.0 : now < pulseEnd ? -0.5 : 0;
        if (reversePower == 0 && !wasReversing) {
            if (pad.x && !previous.x) intakeEnabled = !intakeEnabled;
            if (pad.dpad_right && !previous.dpad_right) transferEnabled = !transferEnabled;
        }

        if (pad.back && !previous.back) {
            wheels = wheels == Wheels.BOTH ? Wheels.NECTAR
                    : wheels == Wheels.NECTAR ? Wheels.POLLEN : Wheels.BOTH;
        }
        if (pad.dpad_down && !previous.dpad_down) flywheelsEnabled = !flywheelsEnabled;
        if (pad.a && !previous.a) rampDown = !rampDown;
        previous.copy(pad);
    }

    boolean runNectar() {
        return flywheelsEnabled && wheels != Wheels.POLLEN;
    }

    boolean runPollen() {
        return flywheelsEnabled && wheels != Wheels.NECTAR;
    }

    boolean nectarOpen() {
        return bothGates || nectarLatched;
    }

    boolean pollenOpen() {
        return bothGates || pollenLatched;
    }
}
