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

@Autonomous(name = "Motor Power Auto", group = "StarterBot")
public class MotorPowerAuto extends LinearOpMode {

    static final long START_DELAY_MS = 0;   // cat asteapta dupa START (1000 = 1 secunda)

    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAM_CM = 10.4;
    static final double TICKS_PER_CM  = TICKS_PER_REV / (WHEEL_DIAM_CM * Math.PI);
    static final double STRAFE_FACTOR = 1.1;
    static final double DRIVE_POWER   = 0.8;

    static final int    LAUNCHER_TARGET_VELOCITY = 1250;
    static final int    LAUNCHER_MIN_VELOCITY    = 1100;
    static final int    SHOTS                    = 4;
    static final long   FEED_MS                  = 300;  // cat merge transferul pentru o bila
    static final long   BETWEEN_SHOTS_MS         = 300;  // pauza intre bile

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


        for (DcMotor m : driveMotors()) {
            m.setZeroPowerBehavior(BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        waitForStart();
        if (isStopRequested()) return;

        sleep(START_DELAY_MS);

        shoot(SHOTS);

        setPowers(-0.5, 0, 0, -0.5, 3000);

        setPowers(-5.0, -5.0, -5.0, -5.0, 2000);

        setPowers(0, 0, 0, 0, 0);
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
    }

    private void shoot(int n) {
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        for (int i = 0; i < n && opModeIsActive(); i++) {
            timer.reset();
            while (opModeIsActive() && launcher.getVelocity() < LAUNCHER_MIN_VELOCITY && timer.seconds() < 3) {

            }

            transfer.setPower(1);
            transfer2.setPower(1);
            sleep(FEED_MS);
            transfer.setPower(0);
            transfer2.setPower(0);

            sleep(BETWEEN_SHOTS_MS);
        }

        launcher.setVelocity(0);
        transfer.setPower(0);
        transfer2.setPower(0);
    }



    private void setPowers(double lf, double rf, double lb, double rb, long ms) {
        leftFrontDrive.setPower(lf);
        rightFrontDrive.setPower(rf);
        leftBackDrive.setPower(lb);
        rightBackDrive.setPower(rb);

        sleep(ms);
    }


}