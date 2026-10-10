package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class tests {

    private DcMotor LAUNCHER_TARGET_VELOCITY;

    public void init(HardwareMap hwMap) {

        LAUNCHER_TARGET_VELOCITY = hwMap.get(DcMotor.class, "LAUNCHER_TARGET_VELOCITY");

        LAUNCHER_TARGET_VELOCITY.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setLAUNCHER_TARGET_VELOCITY(double speed){

        LAUNCHER_TARGET_VELOCITY.setPower(speed);
    }

}
