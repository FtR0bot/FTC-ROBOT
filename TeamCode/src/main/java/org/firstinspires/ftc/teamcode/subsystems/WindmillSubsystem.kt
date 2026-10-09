package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap

class WindmillSubsystem(hardwareMap: HardwareMap) {

    private val windmillServo: CRServo = hardwareMap.get(CRServo::class.java, "windmill")

    var paddleAngle: Double = 0.0
        private set

    var isFeeding: Boolean = false
        private set

    init {
        windmillServo.direction = DcMotorSimple.Direction.REVERSE
        windmillServo.power = 0.0
    }

    fun update(power: Double, angle: Double = 0.0) {
        windmillServo.power = power
        isFeeding = power > 0.0
        paddleAngle = angle
    }

    fun stop() {
        update(0.0, 0.0)
    }
}
