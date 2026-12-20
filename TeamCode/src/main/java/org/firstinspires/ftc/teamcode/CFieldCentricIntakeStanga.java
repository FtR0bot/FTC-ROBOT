package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "C Field Centric Intake Stanga", group = "StarterBot")
public class CFieldCentricIntakeStanga extends LinearOpMode {

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx launcher;
    private DcMotor intake, transfer, transfer2;
    private CRServo leftIntakeServo, rightIntakeServo;
    private GoBildaPinpointDriver pinpoint;

    public final int LAUNCHER_TARGET_VELOCITY = 1250;
    public final int LAUNCHER_MIN_VELOCITY = 1100;

    private double intakePower = 0;
    private double headingZero = 0;

    @Override
    public void runOpMode() {
        // ---------- Hardware ----------
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer2 = hardwareMap.get(DcMotor.class, "transfer2");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer2.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        transfer.setPower(0);
        transfer2.setPower(0);

        pinpoint.resetPosAndIMU();
        pinpoint.setPosX(9, DistanceUnit.INCH);
        pinpoint.setPosY(9, DistanceUnit.INCH);
        pinpoint.setHeading(90, AngleUnit.DEGREES);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        while (opModeIsActive()) {
            driveFieldCentric();
            handleMechanisms();

            telemetry.addData("Launcher velocity", launcher.getVelocity());
            telemetry.addData("Launcher ready", launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY);
            telemetry.addData("pos x", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("pos y", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("heading", pinpoint.getHeading(AngleUnit.RADIANS));
            telemetry.update();
        }

    }

    private void driveFieldCentric() {
        pinpoint.update();
        double heading = pinpoint.getHeading(AngleUnit.RADIANS);

        if (gamepad1.options) {
            headingZero = heading;
        }
        double angle = heading - headingZero;

        double y = -gamepad1.left_stick_x;
        double x = -gamepad1.left_stick_y;
        double rx = gamepad1.right_stick_x;

        double rotX = x * Math.cos(-angle) - y * Math.sin(-angle);
        double rotY = x * Math.sin(-angle) + y * Math.cos(-angle);

        double max = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);

        frontLeft.setPower((rotY + rotX + rx) / max);
        backLeft.setPower((rotY - rotX + rx) / max);
        frontRight.setPower((rotY - rotX - rx) / max);
        backRight.setPower((rotY + rotX - rx) / max);
    }

    private void handleMechanisms() {
        intakePower = 0;
        double t1 = 0;
        double t2 = 0;

        if (gamepad1.right_bumper) {
            t1 = 1;
            t2 = 1;
        } else if (gamepad1.right_trigger > 0) {
            intakePower = 1;
            t2 = 1;
        } else if (gamepad1.left_bumper) {
            intakePower = -1;
            t1 = -1;
            t2 = -1;
        } else if (gamepad1.left_trigger > 0) {
            intakePower = -1;
            t2 = -1;
        } else if (gamepad1.dpad_left) {
            t1 = -1;
        } else if (gamepad1.dpad_right) {
            t1 = 1;
        } else if (gamepad1.dpad_down) {
            t2 = -1;
        } else if (gamepad1.dpad_up) {
            t2 = 1;
        } else if (gamepad1.a) {
            intakePower = -1;
        } else if (gamepad1.y) {
            intakePower = 1;
        } else if (gamepad1.touchpad) {
            t1 = -1;
            t2 = -1;
        }

        transfer.setPower(t1);
        transfer2.setPower(t2);
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);
    }
}
