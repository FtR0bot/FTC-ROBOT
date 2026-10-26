package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "Mergi In Față 300cm", group = "Autonomous")
public class Autonomus300cm extends LinearOpMode {

    // Declararea motoarelor pentru roțile mecanum
    private DcMotor frontLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor backRightDrive = null;

    // Constante pentru calculul distanței (Roți de 96mm goBILDA, Motoare 19.2:1 Yellow Jacket)
    static final double COUNTS_PER_MOTOR_REV = 537.7;    // Numărul de pulse per rotație pentru motorul 19.2:1
    static final double DRIVE_GEAR_REDUCTION = 1.0;        // Fără reductor suplimentar (transmisie directă pe roată)
    static final double WHEEL_DIAMETER_CM = 9.6;         // Diametrul roții în centimetri (96mm)
    static final double COUNTS_PER_CM = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_CM * Math.PI);

    @Override
    public void runOpMode() {

        // Inițializarea motoarelor din Hardware Map (numele trebuie să corespundă cu cele din Driver Station)
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRightDrive");

        // Setarea direcției motoarelor (în funcție de cum sunt orientate pe șasiu,
        // uneori partea stângă sau dreaptă trebuie inversată. Ajustează dacă robotul merge în spate sau se rotește).
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Resetarea encoderelor la pornire
        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Setarea modului în care rulează encoderele
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // Notă: folosește RUN_USING_ENCODER sau direct RUN_TO_POSITION în metodă
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Gata de pornire. Aștept Start.");
        telemetry.update();

        // Așteaptă apăsarea butonului de Start de pe telecomandă
        waitForStart();

        // Apelarea funcției pentru deplasare înainte: viteză 0.5, distanță 300 cm
        encoderDrive(0.5, 300.0);

        telemetry.addData("Status", "Misiune încheiată! 300cm parcurși.");
        telemetry.update();
        sleep(1000);
    }

    /**
     * Metodă ajutătoare pentru deplasarea robotului pe o distanță fixă în centimetri folosind encoderele.
     */
    public void encoderDrive(double speed, double centimeters) {
        int newFrontLeftTarget;
        int newFrontRightTarget;
        int newBackLeftTarget;
        int newBackRightTarget;

        if (opModeIsActive()) {
            // Calculează numărul total de pulse necesare pentru distanța dorită
            int moveTicks = (int) (centimeters * COUNTS_PER_CM);

            // Setează poziția țintă adăugând ticks-urile calculate la poziția curentă
            newFrontLeftTarget = frontLeftDrive.getCurrentPosition() + moveTicks;
            newFrontRightTarget = frontRightDrive.getCurrentPosition() + moveTicks;
            newBackLeftTarget = backLeftDrive.getCurrentPosition() + moveTicks;
            newBackRightTarget = backRightDrive.getCurrentPosition() + moveTicks;

            frontLeftDrive.setTargetPosition(newFrontLeftTarget);
            frontRightDrive.setTargetPosition(newFrontRightTarget);
            backLeftDrive.setTargetPosition(newBackLeftTarget);
            backRightDrive.setTargetPosition(newBackRightTarget);

            // Comută motoarele în modul de rulare către poziția țintă (RUN_TO_POSITION)
            frontLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            frontRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            backLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            // Pornește motoarele cu viteza specificată
            frontLeftDrive.setPower(Math.abs(speed));
            frontRightDrive.setPower(Math.abs(speed));
            backLeftDrive.setPower(Math.abs(speed));
            backRightDrive.setPower(Math.abs(speed));

            // Menține bucla activă până când toate motoarele au ajuns la poziția țintă
            while (opModeIsActive() &&
                    (frontLeftDrive.isBusy() && frontRightDrive.isBusy() && backLeftDrive.isBusy() && backRightDrive.isBusy())) {

                telemetry.addData("Path", "Merg înainte până la: %7d tichete", moveTicks);
                telemetry.addData("Progres", "FL: %7d | FR: %7d", frontLeftDrive.getCurrentPosition(), frontRightDrive.getCurrentPosition());
                telemetry.update();
            }

            // Oprește motoarele după atingerea țintei
            frontLeftDrive.setPower(0);
            frontRightDrive.setPower(0);
            backLeftDrive.setPower(0);
            backRightDrive.setPower(0);

            // Revino la modul normal de funcționare al motoarelor
            frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}