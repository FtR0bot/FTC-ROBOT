package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Autonomie Mecanum 240F 120S", group = "Autonom")
public class AutoTest extends LinearOpMode {

    // ====== Motoare ======
    private DcMotor stangaFata, dreaptaFata, stangaSpate, dreaptaSpate;

    // ====== Constante (AJUSTEAZA pentru robotul tau) ======
    // Exemplu: motor goBILDA 5203 (312 RPM) => 537.7 ticks / rotatie
    private static final double TICKS_PER_REV = 537.7;
    // Diametrul rotii mecanum in cm (96 mm = 9.6 cm)
    private static final double DIAMETRU_ROATA_CM = 9.6;
    // Raport de transmisie dupa motor (1.0 daca nu ai angrenaje externe)
    private static final double RAPORT_TRANSMISIE = 1.0;

    private static final double TICKS_PER_CM =
            (TICKS_PER_REV * RAPORT_TRANSMISIE) / (Math.PI * DIAMETRU_ROATA_CM);

    // La deplasare laterala rotile mecanum aluneca => se parcurge mai putin.
    // Masoara si ajusteaza (de obicei 1.0 - 1.2).
    private static final double FACTOR_STRAFE = 1.1;

    private static final double PAWER = 0.5;

    @Override
    public void runOpMode() {
        // Numele trebuie sa coincida cu cele din configuratia Robot Controller
        stangaFata  = hardwareMap.get(DcMotor.class, "frontLeft");
        dreaptaFata = hardwareMap.get(DcMotor.class, "frontRight");
        stangaSpate = hardwareMap.get(DcMotor.class, "backLeft");
        dreaptaSpate = hardwareMap.get(DcMotor.class, "backRight");

        // Motoarele din partea stanga sunt montate in oglinda
        stangaFata.setDirection(DcMotorSimple.Direction.REVERSE);
        stangaSpate.setDirection(DcMotorSimple.Direction.REVERSE);
        dreaptaFata.setDirection(DcMotorSimple.Direction.FORWARD);
        dreaptaSpate.setDirection(DcMotorSimple.Direction.FORWARD);

        setZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        telemetry.addLine("Gata. Apasa START.");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            // 1) Inainte 240 cm
            deplasare(240, 240, 240, 240, 1.0);

            // 2) Stanga (strafe) 120 cm
            //    Stanga: FL -, FR +, BL +, BR -
            deplasare(-120, 120, 120, -120, FACTOR_STRAFE);

            // 3) Oprire
            opresteTot();
        }
    }

    /**
     * Muta fiecare roata cu distanta data (cm, cu semn).
     * Ordine: stangaFata, dreaptaFata, stangaSpate, dreaptaSpate.
     */
    private void deplasare(double fl, double fr, double bl, double br, double factor) {
        stangaFata.setTargetPosition(stangaFata.getCurrentPosition() + (int) (fl * factor * TICKS_PER_CM));
        dreaptaFata.setTargetPosition(dreaptaFata.getCurrentPosition() + (int) (fr * factor * TICKS_PER_CM));
        stangaSpate.setTargetPosition(stangaSpate.getCurrentPosition() + (int) (bl * factor * TICKS_PER_CM));
        dreaptaSpate.setTargetPosition(dreaptaSpate.getCurrentPosition() + (int) (br * factor * TICKS_PER_CM));

        setMode(DcMotor.RunMode.RUN_TO_POSITION);

        stangaFata.setPower(PAWER);
        dreaptaFata.setPower(PAWER);
        stangaSpate.setPower(PAWER);
        dreaptaSpate.setPower(PAWER);

        while (opModeIsActive() && (stangaFata.isBusy() || dreaptaFata.isBusy()
                || stangaSpate.isBusy() || dreaptaSpate.isBusy())) {
            telemetry.addData("FL", stangaFata.getCurrentPosition());
            telemetry.addData("FR", dreaptaFata.getCurrentPosition());
            telemetry.addData("BL", stangaSpate.getCurrentPosition());
            telemetry.addData("BR", dreaptaSpate.getCurrentPosition());
            telemetry.update();
        }

        opresteTot();
        sleep(200);
    }

    private void opresteTot() {
        stangaFata.setPower(0);
        dreaptaFata.setPower(0);
        stangaSpate.setPower(0);
        dreaptaSpate.setPower(0);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setMode(DcMotor.RunMode mode) {
        stangaFata.setMode(mode);
        dreaptaFata.setMode(mode);
        stangaSpate.setMode(mode);
        dreaptaSpate.setMode(mode);
    }

    private void setZeroPower(DcMotor.ZeroPowerBehavior b) {
        stangaFata.setZeroPowerBehavior(b);
        dreaptaFata.setZeroPowerBehavior(b);
        stangaSpate.setZeroPowerBehavior(b);
        dreaptaSpate.setZeroPowerBehavior(b);
    }
}