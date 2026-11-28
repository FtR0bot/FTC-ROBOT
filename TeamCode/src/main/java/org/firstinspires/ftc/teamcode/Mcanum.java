
package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Mecanum", group = "StarterBot")
//@Disabled
public class Mcanum extends OpMode {


    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transfer = null;
    private DcMotor transfer2 = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;





    // 1350 ticks/s = 50% faster than the previous 900 ticks/s
    public final int LAUNCHER_TARGET_VELOCITY = 1250;
    public final int LAUNCHER_MIN_VELOCITY = 1350;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    double intakePower;

    @Override
    public void init() {

        leftFrontDrive = hardwareMap.get(DcMotor.class, "front_left");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "front_right");
        leftBackDrive = hardwareMap.get(DcMotor.class, "back_left");
        rightBackDrive = hardwareMap.get(DcMotor.class, "back_right");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer2 = hardwareMap.get(DcMotor.class, "transfer2");

        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        transfer.setPower(0);
        transfer2.setPower(0);
        launcher.setVelocity(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {

        mecanumDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Triggers", "left (%.2f, right (%.2f)",gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher velocity", "%.0f / %d ticks/s", launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
    }


    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = - forward - strafe - rotate;
        rightFrontPower = - forward + strafe + rotate;
        leftBackPower =  forward + strafe - rotate;
        rightBackPower =  forward - strafe + rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void launch() {

        if (gamepad1.right_bumper) {
            transfer.setPower(1);
            intakePower = 1;
            transfer2.setPower(1);
        } else {
            transfer.setPower(0);
            intakePower = 0;
            transfer2.setPower(0);
        }

        if (gamepad1.a) {     //daca apesi x
            transfer.setPower(1);
        } else {
            transfer.setPower(0);
        }

        if (gamepad1.b) {    //daca apesi o
            transfer.setPower(-1);
        } else {
            transfer.setPower(0);
        }

        // Use velocity (ticks/s), not setPower(): setPower() is clamped to -1..1,
        // so values like 900/1100 always meant full power.
        if (gamepad1.y) {    //daca apesi triunghi
            launcher.setVelocity(0);
        } else if (gamepad1.x) {    //daca apesi patrat
            launcher.setVelocity(-LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }

        if (gamepad1.dpad_up) {
            transfer2.setPower(1);
        } else {
            transfer2.setPower(0);
        }

        if (gamepad1.dpad_down) {
            transfer2.setPower(-1);
        } else {
            transfer2.setPower(0);
        }

        if (gamepad1.right_trigger>0.5) {
            transfer2.setPower(1);
            intakePower = 1;
        } else {
            transfer2.setPower(0);
            intakePower = 0;

        }

        if (gamepad1.right_trigger > 0.5) {
            transfer2.setPower(1);
            intakePower = 1;
        } else {
            transfer2.setPower(0);
            intakePower = 0;

        }

    }
}




