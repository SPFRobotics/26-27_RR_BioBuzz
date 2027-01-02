package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.junit.Test;

import static org.junit.Assert.*;

public class OnePlayerControlsTest {
    private final Gamepad pad = new Gamepad();
    private final OnePlayerControls controls = new OnePlayerControls(pad);

    @Test public void buttonsHeldAtPlayDoNotActivateMechanisms() {
        pad.left_bumper = pad.right_bumper = pad.dpad_down = true;
        pad.x = pad.a = pad.b = pad.dpad_right = true;
        pad.right_trigger = 1;
        OnePlayerControls held = new OnePlayerControls(pad);
        held.update(pad, 0);
        assertFalse(held.nectarOpen());
        assertFalse(held.pollenOpen());
        assertFalse(held.flywheelsEnabled);
        assertFalse(held.intakeEnabled);
        assertFalse(held.transferEnabled);
        assertFalse(held.rampDown);
        assertEquals(0, held.reversePower, 0);
    }

    @Test public void rampStartsUpAndTogglesOncePerPress() {
        assertFalse(controls.rampDown);
        pad.a = true;
        controls.update(pad, 0);
        assertTrue(controls.rampDown);
        controls.update(pad, 0.02);
        assertTrue(controls.rampDown);
        pad.a = false;
        controls.update(pad, 0.04);
        assertTrue(controls.rampDown);
        pad.a = true;
        controls.update(pad, 0.06);
        assertFalse(controls.rampDown);
    }

    @Test public void gatesToggleIndependentlyAndTriggerRestoresPreviousSelection() {
        pad.left_bumper = true;
        controls.update(pad, 0);
        controls.update(pad, 0.02);
        assertTrue(controls.nectarOpen());
        assertFalse(controls.pollenOpen());

        pad.left_bumper = false;
        pad.right_trigger = 1;
        controls.update(pad, 0.04);
        assertTrue(controls.nectarOpen());
        assertTrue(controls.pollenOpen());
        pad.right_bumper = true;
        controls.update(pad, 0.06);
        pad.right_trigger = 0;
        controls.update(pad, 0.08);
        assertTrue(controls.nectarOpen());
        assertFalse(controls.pollenOpen());

        pad.right_bumper = false;
        controls.update(pad, 0.10);
        pad.left_bumper = pad.right_bumper = true;
        controls.update(pad, 0.12);
        assertFalse(controls.nectarOpen());
        assertTrue(controls.pollenOpen());
    }

    @Test public void reversePreservesIntakeAndTransferThroughRelease() {
        pad.x = true;
        controls.update(pad, 0);
        pad.x = false;
        pad.y = true;
        controls.update(pad, 0.02);
        assertEquals(-1, controls.reversePower, 0);
        pad.dpad_right = true;
        controls.update(pad, 0.04);
        pad.y = false;
        pad.x = true;
        controls.update(pad, 0.06);
        controls.update(pad, 0.08);
        assertEquals(0, controls.reversePower, 0);
        assertTrue(controls.intakeEnabled);
        assertFalse(controls.transferEnabled);
        pad.dpad_right = false;
        controls.update(pad, 0.10);
        pad.dpad_right = true;
        controls.update(pad, 0.12);
        assertTrue(controls.transferEnabled);
    }

    @Test public void pulseLastsOneTenthSecondAndDoesNotRepeatWhileHeld() {
        pad.b = true;
        controls.update(pad, 0);
        assertEquals(-0.5, controls.reversePower, 0);
        controls.update(pad, 0.099);
        assertEquals(-0.5, controls.reversePower, 0);
        controls.update(pad, 0.100);
        assertEquals(0, controls.reversePower, 0);
    }

    @Test public void flywheelsAndHeadingReactOncePerPress() {
        pad.dpad_down = pad.start = true;
        controls.update(pad, 0);
        assertTrue(controls.resetHeading);
        controls.update(pad, 0.02);
        assertFalse(controls.resetHeading);
        assertTrue(controls.flywheelsEnabled);
        pad.dpad_down = false;
        controls.update(pad, 0.04);
        pad.dpad_down = true;
        controls.update(pad, 0.06);
        assertFalse(controls.flywheelsEnabled);
    }

    @Test public void wheelSelectionRespectsMasterToggle() {
        assertFalse(controls.runNectar());
        assertFalse(controls.runPollen());
        pad.dpad_down = true;
        controls.update(pad, 0);
        assertTrue(controls.runNectar());
        assertTrue(controls.runPollen());
        pad.back = true;
        controls.update(pad, 0.02);
        controls.update(pad, 0.04);
        assertTrue(controls.runNectar());
        assertFalse(controls.runPollen());
        pad.back = pad.dpad_down = false;
        controls.update(pad, 0.06);
        pad.back = true;
        controls.update(pad, 0.08);
        assertFalse(controls.runNectar());
        assertTrue(controls.runPollen());
        pad.back = false;
        pad.dpad_down = true;
        controls.update(pad, 0.10);
        pad.back = true;
        controls.update(pad, 0.12);
        assertEquals(OnePlayerControls.Wheels.BOTH, controls.wheels);
        assertFalse(controls.runNectar());
        assertFalse(controls.runPollen());
    }

    @Test public void turretTrackingAndCellAreIndependent() {
        assertTrue(controls.tracking);
        assertNull(controls.cell);
        pad.left_stick_button = pad.right_stick_button = true;
        controls.update(pad, 0);
        controls.update(pad, 0.02);
        assertFalse(controls.tracking);
        assertEquals(Turret.Cell.AUDIENCE, controls.cell);
        pad.left_stick_button = pad.right_stick_button = false;
        controls.update(pad, 0.04);
        pad.left_stick_button = pad.right_stick_button = true;
        controls.update(pad, 0.06);
        assertTrue(controls.tracking);
        assertEquals(Turret.Cell.FAR, controls.cell);
        pad.left_stick_button = false;
        controls.update(pad, 0.08);
        pad.left_stick_button = true;
        controls.update(pad, 0.10);
        assertTrue(controls.tracking);
        assertNull(controls.cell);
    }
}
