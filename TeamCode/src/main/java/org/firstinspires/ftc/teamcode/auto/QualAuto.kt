package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field

/*
 * Lean waypoint-based autonomous.
 * Drives through AutoPoses.steps in order, running each step's AutoAction upon arrival.
 * Edit AutoPoses.kt to customize the startPose and steps list.
 */
abstract class QualAuto(private val alliance: Alliance) : LinearOpMode() {
    /** Starting pose (written for RED; BLUE flips automatically). */
    protected open val startPose: Pose
        get() = AutoPoses.startPose

    /** Ordered list of poses to visit and actions to run at each pose (written for RED). */
    protected open fun steps(): List<AutoStep> = AutoPoses.steps

    /** True to flip RED coordinates to BLUE via Field.forAlliance(); false to use coordinates as-is. */
    protected open val flipForAlliance: Boolean = true

    override fun runOpMode() {
        val robot = AutoRobot(
            hardwareMap = hardwareMap,
            telemetry = telemetry,
            alliance = alliance,
            isActive = { opModeIsActive() },
        )
        val routeRunner = AutoRouteRunner(robot)

        val start = if (flipForAlliance) Field.forAlliance(startPose, alliance) else startPose
        routeRunner.prepareInit(start, steps())

        while (opModeInInit()) {
            routeRunner.updateInit()
            telemetry.addData(this::class.simpleName ?: "QualAuto", alliance)
            telemetry.addData("Steps", steps().size)
            telemetry.addData(
                "Start pose",
                "x %.1f  y %.1f  h %.0f".format(start.x(), start.y(), Math.toDegrees(start.heading()))
            )
            telemetry.addData(
                "Hood",
                "target %.2f | servo %.2f".format(robot.shooter.hood.position, robot.shooter.hood.servo.position)
            )
            telemetry.update()
            sleep(20)
        }
        if (isStopRequested) return

        // Set start pose again after START so Pinpoint does not miss it while calibrating.
        robot.resetPose(start)

        try {
            routeRunner.run(steps(), flipForAlliance = flipForAlliance)
            routeRunner.holdUntilStopped()
        } finally {
            robot.stop()
        }
    }
}

@Autonomous(name = "Qual Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
class QualAutoRed : QualAuto(Alliance.RED)

@Autonomous(name = "Qual Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
class QualAutoBlue : QualAuto(Alliance.BLUE)
