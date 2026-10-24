package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * ssda
 */
public class ControlGamepad {

    @TeleOp(name = "Control Gamepad", group = "TeleOp")
    public class controlGamepad extends OpMode {

        private DcMotorEx motorBrat = null;
        private DcMotor motorIntake = null;
        private DcMotor servoBrat = null;
        private CRServo leftIntakeServo = null;
        private CRServo rightIntakeServo = null;

        public final int LAUNCHER_TARGET_VELOCITY = 1250; //2678 RPM
        public final int LAUNCHER_MIN_VELOCITY = 1200; //2571 RPM

        @Override
        public void init() {
            motorBrat = hardwareMap.get(DcMotorEx.class, "launcher");
            motorIntake = hardwareMap.get(DcMotor.class, "intake");
            servoBrat = hardwareMap.get(DcMotor.class, "windmillServo");
            leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
            rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

            // Inversează dacă motorul se învârte în sensul greșit
            motorIntake.setDirection(DcMotorSimple.Direction.REVERSE);

            motorBrat.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        @Override
        public void loop() {
            // X (Cross) apăsat -> pornește intake-ul
            if (gamepad1.a) {
                motorIntake.setPower(1.0);
                leftIntakeServo.setPower(1.0);
                rightIntakeServo.setPower(1.0);
            } else {
                motorIntake.setPower(0.0);
                leftIntakeServo.setPower(0.0);
                rightIntakeServo.setPower(0.0);
            }

            // Triunghi apăsat -> pornește brațul
            if (gamepad1.y) {
                motorBrat.setPower(0.6);
            } else {
                motorBrat.setPower(0.0);
            }

            if (gamepad1.right_bumper) {
                motorBrat.setVelocity(LAUNCHER_TARGET_VELOCITY);
            } else {
                motorBrat.setVelocity(0);
            }

            if (gamepad1.right_bumper && motorBrat.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                servoBrat.setPower(1);
            } else {
                servoBrat.setPower(0);
            }

            telemetry.addData("Right Bumper (B)", gamepad1.right_bumper);
            telemetry.addData("Cross (A)", gamepad1.a);
            telemetry.addData("Triangle (Y)", gamepad1.y);
            telemetry.update();
        }
    }

}
