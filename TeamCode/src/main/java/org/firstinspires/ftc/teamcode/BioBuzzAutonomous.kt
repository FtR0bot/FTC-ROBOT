package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.subsystems.*

@Autonomous(name = "BioBuzz Test Drive Forward", group = "BioBuzz")
class BioBuzzAutonomous : LinearOpMode() {

    override fun runOpMode() {
        // Initialize robot subsystems
        val drivetrain = Drivetrain(hardwareMap)
        val intake = IntakeSubsystem(hardwareMap)
        val launcher = LauncherSubsystem(hardwareMap)
        val windmill = WindmillSubsystem(hardwareMap)

        val auto = AutoSubsystem(
            hardwareMap = hardwareMap,
            drivetrain = drivetrain,
            intake = intake,
            launcher = launcher,
            windmill = windmill
        )

        // Step 1: Drive forward 50 cm (~20 inches) at 30% power
        auto.driveCm(50.0, power = 0.3, timeoutSec = 5.0)

        // Read battery voltage or default to 12.0V
        val batteryVoltage = hardwareMap.voltageSensor.firstOrNull()?.voltage ?: 12.0

        telemetry.addData("Status", "Initialized & Ready")
        telemetry.addData("Steps Configured", auto.stepCount)
        telemetry.addData("Target Distance", "50 cm")
        telemetry.update()

        // Wait for Driver Station START button
        waitForStart()

        auto.start(getRuntime())

        // Main execution loop while running
        while (opModeIsActive() && !auto.isFinished) {
            val status = auto.update(getRuntime(), batteryVoltage)

            telemetry.addData("Auto Status", status)
            telemetry.addData("Left Encoder", drivetrain.leftEncoder)
            telemetry.addData("Right Encoder", drivetrain.rightEncoder)
            telemetry.addData("Heading", "%.1f deg", auto.currentHeading)
            telemetry.update()
        }

        // Safety stop after autonomous finishes
        auto.stop()
        telemetry.addData("Status", "Autonomous Drive Complete!")
        telemetry.update()
    }
}
