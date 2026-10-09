package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap

class Drivetrain(hardwareMap: HardwareMap) {

    private val leftDrive: DcMotor = hardwareMap.get(DcMotor::class.java, "left_drive")
    private val rightDrive: DcMotor = hardwareMap.get(DcMotor::class.java, "right_drive")

    init {
        leftDrive.direction = DcMotorSimple.Direction.FORWARD
        rightDrive.direction = DcMotorSimple.Direction.REVERSE

        leftDrive.zeroPowerBehavior = BRAKE
        rightDrive.zeroPowerBehavior = BRAKE

        leftDrive.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        rightDrive.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }

    val leftEncoder: Int
        get() = leftDrive.currentPosition

    val rightEncoder: Int
        get() = rightDrive.currentPosition

    fun resetEncoders() {
        leftDrive.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER
        rightDrive.mode = DcMotor.RunMode.STOP_AND_RESET_ENCODER

        leftDrive.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        rightDrive.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }

    fun setRawPowers(leftPower: Double, rightPower: Double) {
        leftDrive.power = leftPower
        rightDrive.power = rightPower
    }

    fun stop() {
        setRawPowers(0.0, 0.0)
    }
}
