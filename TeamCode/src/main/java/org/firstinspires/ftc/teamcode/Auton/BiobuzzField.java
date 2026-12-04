package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.PoseFactory;

final class BiobuzzField {
    private static final double FIELD_CENTER_INCHES = 72.0;

    private BiobuzzField() { }

    static PoseFactory redFromBlue() {
        return PoseFactory.degrees().rotateAround(FIELD_CENTER_INCHES, FIELD_CENTER_INCHES, 180.0);
    }
}
