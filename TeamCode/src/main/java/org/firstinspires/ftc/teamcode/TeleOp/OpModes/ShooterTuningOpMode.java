package org.firstinspires.ftc.teamcode.TeleOp.OpModes;

import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.bkD;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.bkF;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.bkI;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.bkP;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.ckD;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.ckF;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.ckI;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.ckP;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkA;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkD;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkI;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkP;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkS;
import static org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig.vkV;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.TeleOp.TeleOpConfig;
import org.firstinspires.ftc.teamcode.util.Conversions;
import org.firstinspires.ftc.teamcode.util.control.PIDFControllerEx;


@Configurable
@TeleOp(name="Shooter TUNER", group="misc")
public class ShooterTuningOpMode extends OpMode {
    public static int targetRPM = -4050; // max k

    private DcMotorEx shooter;
    private DcMotorEx intake1, intake2;
    private Servo transfer;
    private boolean transferActive;
    private final double tpr = Conversions.TPR_6000_RPM;

    private double targetVel = 0;
    private double currentVel = 0;
    private double currentRPM = 0;
    private double error = 0;
    private double output = 0;

    private static double p,i,d,f;
    private double s,v,a;
    private final PIDFControllerEx pidf = new PIDFControllerEx(0,0,0,0);
    private TelemetryManager panels;
    private TeleOpConfig.TuningModes mode = TeleOpConfig.TuningModes.BUILT_IN;


    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        mode = TeleOpConfig.TuningMode;

        shooter = hardwareMap.get(DcMotorEx.class, "flywheel");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        intake1 = hardwareMap.get(DcMotorEx.class, "intake1");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer = hardwareMap.get(Servo.class, "transfer");

        shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        apply_mode();

        targetVel = Conversions.rpmToTps(targetRPM, tpr);

        panels.addData("status: ", "initialized");
        panels.addData("mode: ", mode);
        panels.update(telemetry);
    }

    @Override
    public void start() {
        telemetry.clear();
        pidf.reset();
    }

    @Override
    public void loop() {
        if (TeleOpConfig.TuningMode != mode) {
            mode = TeleOpConfig.TuningMode;
            apply_mode();
        }
        //update_vals();
        targetVel = Conversions.rpmToTps(targetRPM, tpr);
        currentVel = Math.abs(shooter.getVelocity());
        currentRPM = Conversions.tpsToRpm(currentVel, tpr);
        error = -1*targetRPM - currentRPM;

        if (mode == TeleOpConfig.TuningModes.BUILT_IN) {
            shooter_builtin();
        } else {
            shooter_custom();
        }

        intake1.setPower(1);
        intake2.setPower(1);

        panels.addData("mode", mode);
        panels.addData("targetVel ticks", targetVel);
        panels.addData("currentVel ticks", currentVel);
        panels.addData("targetRPM", targetRPM);
        panels.addData("currentRPM", currentRPM);
        panels.addData("error", error);
        panels.addData("output", output);
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setPower(0);
    }

    private void shooter_builtin() {
        shooter.setVelocityPIDFCoefficients(p, i, d, f);
        shooter.setVelocity(targetVel);
        output = shooter.getPower();
    }

    private void shooter_custom() {
        push_custom_gains();
        output = targetRPM == 0 ? 0 : pidf.calculate(currentRPM, targetRPM);
        if (targetRPM == 0) pidf.reset();
        shooter.setPower(output);
    }

    private void apply_mode() {
        //update_vals();
        pidf.reset();
        if (mode == TeleOpConfig.TuningModes.BUILT_IN) {
            shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            shooter.setVelocityPIDFCoefficients(p, i, d, f);
        } else {
            shooter.setPower(0);
            shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            push_custom_gains();
            pidf.setDerivativeFilter(0.2);
            pidf.setOutputRange(0, 1);
        }
    }

    private void push_custom_gains() {
        if (mode == TeleOpConfig.TuningModes.SVA) {
            pidf.setPID(p, i, d).setOutputRange(0, 1);
            pidf.setF(0).setSVA(s, v, a);
        } else {
            pidf.setPID(p, i, d).setOutputRange(0, 1);
            pidf.setF(f).setSVA(0, 0, 0);
        }
    }

    private void update_vals() {
        switch (mode) {
            case BUILT_IN:
                p = bkP; i = bkI; d = bkD; f = bkF;
                break;
            case CUSTOM:
                p = ckP; i = ckI; d = ckD; f = ckF;
                break;
            case SVA:
                p = vkP; i = vkI; d = vkD;
                s = vkS; v = vkV; a = vkA;
                break;
        }
    }

    private void transfer() {
        if(gamepad1.right_trigger > 0.15){
            transfer.setPosition(0.85);
            transferActive = true;
        }else{
            transfer.setPosition(0.7);
            transferActive = false;
        }
    }
}
