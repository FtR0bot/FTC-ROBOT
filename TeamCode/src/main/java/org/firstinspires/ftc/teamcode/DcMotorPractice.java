package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "DcMotorPractice" , group = "Iterative Opmode")
public class DcMotorPractice extends OpMode {
    tests bench = new tests();

    @Override
    public void init() {
 bench.init(hardwareMap);
    }

    @Override
    public void loop() {
bench.setLAUNCHER_TARGET_VELOCITY(0.5);
    }
}

