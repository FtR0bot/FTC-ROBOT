package org.firstinspires.ftc.teamcode;



import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

@TeleOp(name = "Star", group = "Mecanum")
public class TransferTest extends OpMode {
    private DcMotor transfer = null;


    @Override
    public void init() {
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            transfer.setPower(1);
        } else {
            transfer.setPower(0);
        }

    }


}
