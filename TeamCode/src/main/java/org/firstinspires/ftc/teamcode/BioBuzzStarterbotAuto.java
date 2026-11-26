package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Autonom_Mecanum_4Trageri_5Spate_2Dreapta", group = "Mecanum")
public class BioBuzzStarterbotAuto extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private Servo shooterServo;

    private static final double SHOOTER_REST_POS = 0.0;
    private static final double SHOOTER_PUSH_POS = 1.0;

    // Ajustează aceste valori pe teren pentru 5 căsuțe în spate și 2 căsuțe la dreapta
    private static final double BACK_POWER = -0.6;
    private static final long BACK_TIME_MS = 2750;

    private static final double STRAFE_RIGHT_POWER = 0.5;
    private static final long STRAFE_RIGHT_TIME_MS = 900;

    @Override
    public void runOpMode() throws InterruptedException {

        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");
        shooterServo = hardwareMap.get(Servo.class, "shooter_servo");

        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterServo.setPosition(SHOOTER_REST_POS);

        telemetry.addData("Stare", "Mecanum Inițializat!");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) return;

        // 1. 4 TRAGERI
        for (int i = 1; i <= 4 && opModeIsActive(); i++) {
            telemetry.addData("Meci", "Lansare piesa %d din 4...", i);
            telemetry.update();

            shooterServo.setPosition(SHOOTER_PUSH_POS);
            sleep(600);

            shooterServo.setPosition(SHOOTER_REST_POS);
            sleep(600);
        }

        if (!opModeIsActive()) return;
        sleep(300);

        // 2. 5 CĂSUȚE ÎN SPATE
        telemetry.addData("Meci", "Mers în spate (5 căsuțe)...");
        telemetry.update();
        setDrivePowers(BACK_POWER, BACK_POWER, BACK_POWER, BACK_POWER);
        sleep(BACK_TIME_MS);

        stopDrive();
        if (!opModeIsActive()) return;
        sleep(300);

        // 3. 2 CĂSUȚE LATERAL DREAPTA (STRAFE)
        telemetry.addData("Meci", "Strafe dreapta (2 căsuțe)...");
        telemetry.update();
        setDrivePowers(
                STRAFE_RIGHT_POWER,
                -STRAFE_RIGHT_POWER,
                -STRAFE_RIGHT_POWER,
                STRAFE_RIGHT_POWER
        );
        sleep(STRAFE_RIGHT_TIME_MS);

        // Oprire finală
        stopDrive();
        telemetry.addData("Stare", "Autonom Finalizat!");
        telemetry.update();
    }

    private void setDrivePowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    private void stopDrive() {
        setDrivePowers(0, 0, 0, 0);
    }

}
