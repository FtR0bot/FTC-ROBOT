package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Autonomie mecanum (facuta dupa TeleOp-ul "Mecanum" / Mcanum.java):
 *  1. Trage de 4 ori
 *  2. Merge 5 patrate in spate
 *  3. Merge 2 patrate la dreapta
 *  4. Stop
 */
@Autonomous(name = "Front Park", group = "StarterBot")
public class frontPark extends LinearOpMode {

    // ---------- Drive ----------
    // goBILDA 312 RPM = 537.7 ticks/rotatie; roata mecanum goBILDA = 104 mm
    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAM_CM = 10.4;
    static final double TICKS_PER_CM  = TICKS_PER_REV / (WHEEL_DIAM_CM * Math.PI);
    static final double TILE_CM       = 60.96;   // un patrat = 24 inch
    static final double STRAFE_FACTOR = 1.1;     // creste daca strafe-ul ramane scurt
    static final double DRIVE_POWER   = 0.5;

    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // ---------- Hardware (aceleasi nume ca in TeleOp) ----------
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "front_left");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "front_right");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "back_left");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "back_right");

        // Aceleasi directii ca in TeleOp
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotor m : driveMotors()) {
            m.setZeroPowerBehavior(BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        waitForStart();
        if (isStopRequested()) return;

        // 2. 5 patrate in spate
        drive(0 * TILE_CM, 60);

        // 3. 2 patrate la dreapta
        drive(44, 0 * TILE_CM);
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
    }

    /**
     * Misca robotul cu encodere.
     * forwardCm: pozitiv = fata, negativ = spate
     * rightCm:   pozitiv = dreapta, negativ = stanga
     * Semnele sunt luate din mecanumDrive() din TeleOp
     * (acolo left_stick_x face strafe, right_stick_x roteste).
     */
    private void drive(double forwardCm, double rightCm) {
        int f = (int) Math.round(forwardCm * TICKS_PER_CM);
        int s = (int) Math.round(rightCm * TICKS_PER_CM * STRAFE_FACTOR);

        int lfTarget = leftFrontDrive.getCurrentPosition()  + (-f - s);
        int rfTarget = rightFrontDrive.getCurrentPosition() + (-f + s);
        int lbTarget = leftBackDrive.getCurrentPosition()   + ( f - s);
        int rbTarget = rightBackDrive.getCurrentPosition()  + ( f + s);

        leftFrontDrive.setTargetPosition(lfTarget);
        rightFrontDrive.setTargetPosition(rfTarget);
        leftBackDrive.setTargetPosition(lbTarget);
        rightBackDrive.setTargetPosition(rbTarget);

        for (DcMotor m : driveMotors()) {
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(DRIVE_POWER);
        }

        while (opModeIsActive() && (leftFrontDrive.isBusy() || rightFrontDrive.isBusy()
                || leftBackDrive.isBusy() || rightBackDrive.isBusy())) {
            telemetry.addData("LF", "%d / %d", leftFrontDrive.getCurrentPosition(), lfTarget);
            telemetry.addData("RF", "%d / %d", rightFrontDrive.getCurrentPosition(), rfTarget);
            telemetry.addData("LB", "%d / %d", leftBackDrive.getCurrentPosition(), lbTarget);
            telemetry.addData("RB", "%d / %d", rightBackDrive.getCurrentPosition(), rbTarget);
            telemetry.update();
        }

        for (DcMotor m : driveMotors()) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        sleep(200);
    }

}