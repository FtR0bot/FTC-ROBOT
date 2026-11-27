package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import static java.lang.Thread.sleep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.robocol.TelemetryMessage;

@Autonomous(name = "Autonomie", group = "Autonom")
public class Autonomie {
    private DcMotor fL , fR , bL , bR , transfer , transfer2 , launcher;

    private static final double TICKS_PER_MOTOR_REV = 537.7;
    private static final double GEAR_REDUCTION = 2.0;
    private static final double WHEEL_DIAMETER_CM = 9.6;
    private static final double TICKS_PER_CM =
            (TICKS_PER_MOTOR_REV * GEAR_REDUCTION) / (Math.PI * WHEEL_DIAMETER_CM);

    private static final double FACTOR_STRAFE = 1.1;

    private static final double PAWER = 0.5;

    public void init() throws InterruptedException {
        fL = hardwareMap.get(DcMotor.class, "front_left");
        fR = hardwareMap.get(DcMotor.class, "front_right");
        bL = hardwareMap.get(DcMotor.class, "back_left");
        bR = hardwareMap.get(DcMotor.class, "back_right");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer2 = hardwareMap.get(DcMotor.class, "transfer2");

        fL.setDirection(DcMotor.Direction.FORWARD);
        fR.setDirection(DcMotor.Direction.REVERSE);
        bL.setDirection(DcMotor.Direction.REVERSE);
        bR.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);

        setZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        if (opModeIsActive()) {
            // 1) Inainte 240 cm
            away(240, 240, 240, 240, 1.0);

            // 2) Stanga (strafe) 120 cm
            //    Stanga: FL -, FR +, BL +, BR -
            away(-120, 120, 120, -120, FACTOR_STRAFE);

            // 3) Oprire
            opresteTot();
        }
    }

    private boolean opModeIsActive() {

        return false;
    }

    private void away (double fl, double fr, double bl, double br, double factor) throws InterruptedException {
        fL.setTargetPosition(fL.getCurrentPosition() + (int) (fl * factor * TICKS_PER_CM));
        fR.setTargetPosition(fR.getCurrentPosition() + (int) (fr * factor * TICKS_PER_CM));
        bL.setTargetPosition(bL.getCurrentPosition() + (int) (bl * factor * TICKS_PER_CM));
        bR.setTargetPosition(bR.getCurrentPosition() + (int) (br * factor * TICKS_PER_CM));

        setMode(DcMotor.RunMode.RUN_TO_POSITION);

        fL.setPower(PAWER);
        fR.setPower(PAWER);
        bL.setPower(PAWER);
        bR.setPower(PAWER);

        while (opModeIsActive() && (fL.isBusy() || fR.isBusy()
                || bL.isBusy() || bR.isBusy())) {

        }

        opresteTot();
        sleep (200);
    }

    private void opresteTot() {
        fL.setPower(0);
        fR.setPower(0);
        bL.setPower(0);
        bR.setPower(0);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setMode(DcMotor.RunMode mode) {
        fL.setMode(mode);
        fR.setMode(mode);
        bL.setMode(mode);
        bR.setMode(mode);
    }

    private void setZeroPower(DcMotor.ZeroPowerBehavior b) {
        fL.setZeroPowerBehavior(b);
        fR.setZeroPowerBehavior(b);
        bL.setZeroPowerBehavior(b);
        bR.setZeroPowerBehavior(b);
    }
}
