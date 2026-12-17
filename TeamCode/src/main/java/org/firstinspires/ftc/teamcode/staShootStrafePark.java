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

@Autonomous(name = "Sta Shoot Strafe Park", group = "StarterBot")
public class staShootStrafePark extends LinearOpMode {

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAM_CM = 10.4;
    static final double TICKS_PER_CM  = TICKS_PER_REV / (WHEEL_DIAM_CM * Math.PI);
    static final double STRAFE_FACTOR = 1.1;
    static final double DRIVE_POWER   = 0.9;
    static final int    LAUNCHER_TARGET_VELOCITY = 1190;
    static final int    LAUNCHER_MIN_VELOCITY    = 1100;
    static final int    SHOTS                    = 4;
    static final long   FEED_MS                  = 300;  // cat merge transferul pentru o bila
    static final long   BETWEEN_SHOTS_MS         = 300;  // pauza intre bile
    static final double CM_PER_180 = 113;   // de calibrat pe robot

    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private DcMotorEx launcher;
    private DcMotor intake, transfer, transfer2;
    private CRServo leftIntakeServo, rightIntakeServo;

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "front_left");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "front_right");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "back_left");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "back_right");
        intake          = hardwareMap.get(DcMotor.class, "intake");
        launcher        = hardwareMap.get(DcMotorEx.class, "launcher");
        leftIntakeServo  = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        transfer        = hardwareMap.get(DcMotor.class, "transfer");
        transfer2       = hardwareMap.get(DcMotor.class, "transfer2");

        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : driveMotors()) {
            m.setZeroPowerBehavior(BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        transfer.setPower(0);
        transfer2.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        telemetry.addData("Status", "Initialized - apasa START");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        sleep(6000);

        shoot(SHOTS);

        rotate(180);

        drive(0 , 150);

        drive(5, 0);

        stopAll();
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
    }

    private void shoot(int n) {
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        for (int i = 0; i < n && opModeIsActive(); i++) {
            // asteapta pana lansatorul e la viteza (max 3 sec)
            timer.reset();
            while (opModeIsActive() && launcher.getVelocity() < LAUNCHER_MIN_VELOCITY && timer.seconds() < 3) {
                telemetry.addData("Velocity", launcher.getVelocity());
                telemetry.addData("Lansari", i);
                telemetry.update();
            }

            // impinge o bila
            transfer.setPower(1);
            transfer2.setPower(1);
            sleep(FEED_MS);
            transfer.setPower(0);
            transfer2.setPower(0);

            telemetry.addData("Lansari", i + 1);
            telemetry.update();
            sleep(BETWEEN_SHOTS_MS);
        }

        launcher.setVelocity(0);
        transfer.setPower(0);
        transfer2.setPower(0);
    }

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
        }



        for (DcMotor m : driveMotors()) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

    }



    private void rotate(double degrees) {   // pozitiv = dreapta, negativ = stanga
        drive(0, 0, degrees);
    }

    private void drive(double forwardCm, double rightCm, double turnDeg) {
        int f = (int) Math.round(forwardCm * TICKS_PER_CM);
        int s = (int) Math.round(rightCm * TICKS_PER_CM * STRAFE_FACTOR);
        int r = (int) Math.round(turnDeg / 180.0 * CM_PER_180 * TICKS_PER_CM);

        int lfTarget = leftFrontDrive.getCurrentPosition() + (-f - s - r);
        int rfTarget = rightFrontDrive.getCurrentPosition() + (-f + s + r);
        int lbTarget = leftBackDrive.getCurrentPosition() + (f - s + r);
        int rbTarget = rightBackDrive.getCurrentPosition() + (f + s - r);

    }

    private void stopAll() {
        for (DcMotor m : driveMotors()) m.setPower(0);
        launcher.setVelocity(0);
        intake.setPower(0);
        transfer.setPower(0);
        transfer2.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
    }
}