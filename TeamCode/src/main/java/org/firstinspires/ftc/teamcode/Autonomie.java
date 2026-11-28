package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Autonomie:
 *   1) inainte 240 cm
 *   2) porneste launcher-ul, asteapta viteza, trage (transfer + intake)
 *   3) strafe stanga 120 cm
 *   4) oprire
 */
@Autonomous(name = "Autonomie", group = "Autonom")
public class Autonomie extends LinearOpMode {

    // ---------------- Hardware ----------------
    private DcMotor fL, fR, bL, bR;
    private DcMotor intake, transfer, transfer2;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo;

    // ---------------- Drive ----------------
    private static final double TICKS_PER_MOTOR_REV = 537.7;
    // 2.0 doar daca aveti reductie 2:1 intre motor si roata; motor direct pe roata -> 1.0
    private static final double GEAR_REDUCTION = 2.0;
    private static final double WHEEL_DIAMETER_CM = 9.6;
    private static final double TICKS_PER_CM =
            (TICKS_PER_MOTOR_REV * GEAR_REDUCTION) / (Math.PI * WHEEL_DIAMETER_CM);

    private static final double FACTOR_STRAFE = 1.1;
    private static final double PUTERE_DRIVE = 0.5;
    private static final double TIMEOUT_MISCARE_S = 5.0;

    // ---------------- Launcher ----------------
    private static final boolean TRAGE = true;               // false = doar se misca, fara aruncare
    private static final double LAUNCHER_VELOCITY = 1100;    // ticks/sec (ca LAUNCHER_MIN_VELOCITY din TeleOp)
    private static final double LAUNCHER_TOLERANTA = 50;     // ticks/sec
    private static final double TIMEOUT_SPINUP_S = 3.0;
    private static final double TIMP_TRAGERE_S = 3.0;        // cat timp ruleaza transferul (toate bilele)

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addData("Status", "Gata - apasa START");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        // 1) Inainte 240 cm
        muta(240, 240, 240, 240, 1.0);

        // 2) Aruncare
        if (TRAGE) trage();

        // 3) Stanga (strafe) 120 cm: FL -, FR +, BL +, BR -
        muta(-120, 120, 120, -120, FACTOR_STRAFE);

        // 4) Oprire
        opresteTot();
        telemetry.addData("Status", "Terminat");
        telemetry.update();
    }

    // =====================================================================
    private void initHardware() {
        fL = hardwareMap.get(DcMotor.class, "front_left");
        fR = hardwareMap.get(DcMotor.class, "front_right");
        bL = hardwareMap.get(DcMotor.class, "back_left");
        bR = hardwareMap.get(DcMotor.class, "back_right");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer2 = hardwareMap.get(DcMotor.class, "transfer2");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        // Aceleasi directii ca in TeleOp (Mcanum)
        fL.setDirection(DcMotor.Direction.FORWARD);
        fR.setDirection(DcMotor.Direction.REVERSE);
        bL.setDirection(DcMotor.Direction.REVERSE);
        bR.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        setZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        opresteMecanisme();
        launcher.setVelocity(0);
    }

    // =====================================================================
    private void muta(double fl, double fr, double bl, double br, double factor) {
        if (!opModeIsActive()) return;

        fL.setTargetPosition(fL.getCurrentPosition() + (int) (fl * factor * TICKS_PER_CM));
        fR.setTargetPosition(fR.getCurrentPosition() + (int) (fr * factor * TICKS_PER_CM));
        bL.setTargetPosition(bL.getCurrentPosition() + (int) (bl * factor * TICKS_PER_CM));
        bR.setTargetPosition(bR.getCurrentPosition() + (int) (br * factor * TICKS_PER_CM));

        setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setPutere(PUTERE_DRIVE);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < TIMEOUT_MISCARE_S
                && (fL.isBusy() || fR.isBusy() || bL.isBusy() || bR.isBusy())) {
            telemetry.addData("Faza", "Miscare");
            telemetry.addData("Tinta FL/FR/BL/BR", "%d / %d / %d / %d",
                    fL.getTargetPosition(), fR.getTargetPosition(),
                    bL.getTargetPosition(), bR.getTargetPosition());
            telemetry.addData("Pozitie FL/FR/BL/BR", "%d / %d / %d / %d",
                    fL.getCurrentPosition(), fR.getCurrentPosition(),
                    bL.getCurrentPosition(), bR.getCurrentPosition());
            telemetry.update();
        }

        setPutere(0);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        sleep(200);
    }

    private void trage() {
        if (!opModeIsActive()) return;

        // Spin-up: asteapta pana launcher-ul ajunge la viteza
        launcher.setVelocity(LAUNCHER_VELOCITY);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < TIMEOUT_SPINUP_S
                && Math.abs(launcher.getVelocity() - LAUNCHER_VELOCITY) > LAUNCHER_TOLERANTA) {
            telemetry.addData("Faza", "Spin-up launcher");
            telemetry.addData("Viteza", "%.0f / %.0f", launcher.getVelocity(), LAUNCHER_VELOCITY);
            telemetry.update();
        }

        // Trage: transfer + transfer2 + intake, ca la butonul de tragere din TeleOp
        transfer.setPower(1);
        transfer2.setPower(1);
        setIntake(1);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < TIMP_TRAGERE_S) {
            telemetry.addData("Faza", "Tragere");
            telemetry.addData("Viteza", "%.0f / %.0f", launcher.getVelocity(), LAUNCHER_VELOCITY);
            telemetry.update();
        }

        opresteMecanisme();
        launcher.setVelocity(0);
    }

    // =====================================================================
    private void opresteTot() {
        setPutere(0);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        opresteMecanisme();
        launcher.setVelocity(0);
    }

    private void opresteMecanisme() {
        transfer.setPower(0);
        transfer2.setPower(0);
        setIntake(0);
    }

    private void setIntake(double p) {
        intake.setPower(p);
        leftIntakeServo.setPower(p);
        rightIntakeServo.setPower(p);
    }

    private void setPutere(double p) {
        fL.setPower(p);
        fR.setPower(p);
        bL.setPower(p);
        bR.setPower(p);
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
