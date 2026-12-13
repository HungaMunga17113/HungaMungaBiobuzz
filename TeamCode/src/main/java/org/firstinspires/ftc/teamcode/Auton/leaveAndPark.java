package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.Arrays;

@Autonomous(name = "Close Leave+Park - 0 tip - turn", group = "Autonomous")
public class leaveAndPark extends LinearOpMode {
    DcMotorEx lb, rb, lf, rf;
    GoBildaPinpointDriver pinpoint;
    DcMotorEx[] dt;
    @Override
    public void runOpMode() {
        lb = hardwareMap.get(DcMotorEx.class, "backLeft");
        rb = hardwareMap.get(DcMotorEx.class, "backRight");
        lf = hardwareMap.get(DcMotorEx.class, "frontLeft");
        rf = hardwareMap.get(DcMotorEx.class, "frontRight");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();
        dt = new DcMotorEx[]{lb, rb, lf, rf};
        for (DcMotorEx motor : dt) {
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }
        // positive power means spin wheel forwards
        lb.setDirection(DcMotorEx.Direction.FORWARD);
        lf.setDirection(DcMotorEx.Direction.REVERSE);
        rb.setDirection(DcMotorEx.Direction.REVERSE);
        rf.setDirection(DcMotorEx.Direction.REVERSE);

        waitForStart();

        resetRuntime();
        double timer = getRuntime();

        all(0.5);
        while (timer < .3) {
            timer = getRuntime();
        }
        timer = getRuntime();
        stopDt();
        /*
        while (timer < .5) {
            timer = getRuntime();
        }
        timer = getRuntime();
        rb.setPower(0.5);
        rf.setPower(0.5);
        lb.setPower(-0.2);
        lf.setPower(-0.2);
        while (timer < 1) {
            timer = getRuntime();
        }
        stopDt();
        */
    }
    private void stopDt() {
        lb.setPower(0);
        lf.setPower(0);
        rb.setPower(0);
        rf.setPower(0);
    }
    private void all(double p) {
        lb.setPower(p);
        lf.setPower(p);
        rb.setPower(p);
        rf.setPower(p);
    }
    private void wait(double s, double t) {
        while (t < s) {
            t = getRuntime();
        }
    }
    private void rt(double t) {
        resetRuntime();
        t = getRuntime();
    }
}
