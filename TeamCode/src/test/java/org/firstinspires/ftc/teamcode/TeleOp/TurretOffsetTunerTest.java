package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.CustomVariable;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class TurretOffsetTunerTest {
    @Test public void dashboardBindingsSurviveInitAndShowBothTurretsCurrentSettings() {
        CustomVariable panel = ReflectionConfig.createVariableFromClass(TurretOffsetTuner.class);
        TurretOffsetTuner.enabled = true;
        TurretOffsetTuner.NECTAR.leftOffsetInches = 8;
        TurretOffsetTuner.POLLEN.aimTrimDegrees = 6;
        new TurretOffsetTuner(null);

        assertEquals(false, panel.getVariable("enabled").getValue());
        checkOffsets((CustomVariable) panel.getVariable("NECTAR"), Turret.NECTAR);
        checkOffsets((CustomVariable) panel.getVariable("POLLEN"), Turret.POLLEN);
    }

    private static void checkOffsets(CustomVariable group, Turret.Params params) {
        assertEquals(params.forwardOffsetInches, group.getVariable("forwardOffsetInches").getValue());
        assertEquals(params.leftOffsetInches, group.getVariable("leftOffsetInches").getValue());
        assertEquals(params.aimTrimDegrees, group.getVariable("aimTrimDegrees").getValue());
    }
}
