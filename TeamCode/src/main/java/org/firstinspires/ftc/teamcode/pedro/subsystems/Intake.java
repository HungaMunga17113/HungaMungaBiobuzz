package org.firstinspires.ftc.teamcode.pedro.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private final DcMotorEx intake1, intake2;

    public Intake(HardwareMap hardwareMap, String motorName1, String motorName2, DcMotorSimple.Direction direction) {
        intake1 = hardwareMap.get(DcMotorEx.class, motorName1);
        intake2 = hardwareMap.get(DcMotorEx.class, motorName2);
        intake1.setDirection(direction);
        intake2.setDirection(direction);
    }

    public void setPower(double power) {
        intake1.setPower(power);
        intake2.setPower(power);
    }
    public void in() { intake1.setPower(1); intake2.setPower(1); }
    public void out() { intake1.setPower(-1); intake2.setPower(-1); }
    public void stop() {setPower(0.0);}
}
