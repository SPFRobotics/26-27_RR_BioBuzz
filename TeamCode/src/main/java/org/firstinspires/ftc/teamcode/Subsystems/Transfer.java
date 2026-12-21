package org.firstinspires.ftc.teamcode.Subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Transfer {

    DcMotor transfer;
    Servo pollenGate;
    Servo nectarGate;
@Config
    public static class TransferConfig{

        public static double pollenOpen=0.48;

        public static double pollenClose=0.35;

        public static double nectarOpen=0.65;

        public static double nectarClose=0.792;



    }


    public Transfer(String transferMotor, String pollenGateName, String nectarGateName, HardwareMap hardwaremap){

        transfer = hardwaremap.get(DcMotor.class, transferMotor);

        pollenGate = hardwaremap.get(Servo.class, pollenGateName);

        nectarGate = hardwaremap.get(Servo.class, nectarGateName);

        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


    }

    public Transfer(HardwareMap hardwareMap){
        this("transfer", "pollenGate", "nectarGate",hardwareMap);
    }


    public void on(){
        transfer.setPower(1);
    }

    public void setPower(double power){
        transfer.setPower(power);
    }

    public void off(){
        transfer.setPower(0);
    }


    public void pollenOpen(){
        pollenGate.setPosition(TransferConfig.pollenOpen);
    }

    public void pollenClose(){
        pollenGate.setPosition(TransferConfig.pollenClose);

    }

    public void nectarOpen(){
        nectarGate.setPosition(TransferConfig.nectarOpen);
    }

    public void nectarClose(){
        nectarGate.setPosition(TransferConfig.nectarClose);
    }


    }


