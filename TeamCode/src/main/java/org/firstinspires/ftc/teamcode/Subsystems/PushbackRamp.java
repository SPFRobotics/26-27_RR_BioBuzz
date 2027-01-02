package org.firstinspires.ftc.teamcode.Subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class PushbackRamp {
    public static double downPosition = 0.13;

    public static double upPosition = 0.61;

   // public static double floatPos = 0.4;

    Servo servo;

    public PushbackRamp(HardwareMap hardwaremap, String servoz) {

        servo = hardwaremap.get(Servo.class, servoz);

        servo.setDirection(Servo.Direction.REVERSE);

    }

    public PushbackRamp(HardwareMap hardwareMap){
        this(hardwareMap, "pushback");
    }

    public void setPos(double pos) {
        servo.setPosition(pos);
    }



    public void down() {
        setPos(downPosition);
    }

    public void up() {
        setPos(upPosition);

    }




}
