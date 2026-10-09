package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap

class IntakeSubsystem(hardwareMap: HardwareMap) {

    private val intakeMotor: DcMotor = hardwareMap.get(DcMotor::class.java, "intake")
    private val leftServo: CRServo = hardwareMap.get(CRServo::class.java, "left_intake_servo")
    private val rightServo: CRServo = hardwareMap.get(CRServo::class.java, "right_intake_servo")

    init {
        intakeMotor.zeroPowerBehavior = BRAKE
        rightServo.direction = DcMotorSimple.Direction.REVERSE
    }

    fun update(power: Double, feedAssist: Double = 0.0) {
        val totalPower = power + feedAssist
        intakeMotor.power = totalPower
        leftServo.power = totalPower
        rightServo.power = totalPower
    }

    fun stop() {
        update(0.0, 0.0)
    }
}
