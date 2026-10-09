package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.subsystems.*

/**
 * BioBuzz Full Autonomous Routine
 *
 * Sequence:
 * 1. Launch pre-loaded game element (3.0s @ 1300 RPM)
 * 2. Drive forward 80 cm to sample/element pickup area
 * 3. Intake element for 2.0s
 * 4. Turn 90° CCW towards scoring goal
 * 5. Drive forward 60 cm into launching range
 * 6. Launch intaked element (3.5s @ 1300 RPM)
 * 7. Backup -40 cm to park in alliance zone
 */
@Autonomous(name = "BioBuzz Full Autonomous", group = "BioBuzz")
class  BioBuzzAutonomousFull : LinearOpMode() {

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

        // =========================================================================
        // AUTONOMOUS ROUTINE SEQUENCE
        // =========================================================================

        // Step 1: Launch pre-loaded element
        auto.launchForSeconds(durationSec = 3.0, targetRpm = 1300.0)

        // Step 2: Drive forward to pickup field element (80 cm / ~31.5 inches)
        auto.driveCm(cm = 80.0, power = 0.5, timeoutSec = 4.0)

        // Step 3: Intake element for 2 seconds
        auto.intakeForSeconds(durationSec = 2.0, power = 1.0)

        // Step 4: Turn 90 degrees CCW
        auto.turnDegrees(degrees = 90.0, maxPower = 0.4, timeoutSec = 3.0)

        // Step 5: Drive forward 60 cm into scoring zone
        auto.driveCm(cm = 60.0, power = 0.5, timeoutSec = 3.0)

        // Step 6: Launch second intaked element
        auto.launchForSeconds(durationSec = 3.5, targetRpm = 1300.0)

        // Step 7: Backup 40 cm to park
        auto.driveCm(cm = -40.0, power = 0.4, timeoutSec = 3.0)

        // =========================================================================

        val batteryVoltage = hardwareMap.voltageSensor.firstOrNull()?.voltage ?: 12.0

        telemetry.addData("Status", "Full Auto Initialized")
        telemetry.addData("Total Sequence Steps", auto.stepCount)
        telemetry.addData("Battery Voltage", "%.2f V", batteryVoltage)
        telemetry.update()

        // Wait for Driver Station START button
        waitForStart()

        auto.start(getRuntime())

        // Main execution loop while running
        while (opModeIsActive() && !auto.isFinished) {
            val status = auto.update(getRuntime(), batteryVoltage)

            telemetry.addData("Auto Progress", status)
            telemetry.addData("Left Encoder", drivetrain.leftEncoder)
            telemetry.addData("Right Encoder", drivetrain.rightEncoder)
            telemetry.addData("Heading Angle", "%.1f°", auto.currentHeading)
            telemetry.update()
        }

        // Ensure all motors/servos stop when finished or stopped
        auto.stop()
        telemetry.addData("Status", "Full Autonomous Sequence Complete!")
        telemetry.update()
    }
}
