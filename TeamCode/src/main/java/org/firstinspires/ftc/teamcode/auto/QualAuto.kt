package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.auto.Poses.AutoPose
import org.firstinspires.ftc.teamcode.auto.Poses.StandardPose
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field

/**
 * Lean waypoint-based autonomous.
 *
 * Drives through [poses]'s [AutoPose.steps] in order, running each step's [AutoAction] upon arrival.
 *
 * To create a new autonomous from any [AutoPose] in `teamcode/auto/Poses/`:
 * ```kotlin
 * @Autonomous(name = "My Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
 * class MyAutoRed : QualAuto(Alliance.RED, MyPose)
 *
 * @Autonomous(name = "My Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
 * class MyAutoBlue : QualAuto(Alliance.BLUE, MyPose)
 * ```
 */
abstract class QualAuto(
    private val alliance: Alliance,
    private val poses: AutoPose = StandardPose,
) : LinearOpMode() {
    /** Starting pose (written for RED; BLUE flips automatically when [flipForAlliance] is true). */
    protected open val startPose: Pose
        get() = poses.startPose

    /** Ordered list of poses to visit and actions to run at each pose (written for RED). */
    protected open fun steps(): List<AutoStep> = poses.steps

    /** False = point the turret straight forward (0 deg); true = auto-aim at the HIVE using odometry. */
    protected open val useAutoAim: Boolean
        get() = poses.useAutoAim

    /** Hood position commanded as soon as autonomous initializes (if no SHOOT step overrides it). */
    protected open val initHoodPosition: Double
        get() = poses.initHoodPosition

    /** True to flip RED coordinates to BLUE via Field.forAlliance(); false to use coordinates as-is. */
    protected open val flipForAlliance: Boolean
        get() = poses.flipForAlliance

    override fun runOpMode() {
        val robot = AutoRobot(
            hardwareMap = hardwareMap,
            telemetry = telemetry,
            alliance = alliance,
            isActive = { opModeIsActive() },
            useAutoAim = useAutoAim,
            blackboard = blackboard,
        )
        val routeRunner = AutoRouteRunner(
            robot = robot,
            defaultInitHoodPosition = initHoodPosition,
        )

        val start = if (flipForAlliance) Field.forAlliance(startPose, alliance) else startPose
        val routeSteps = steps()
        routeRunner.prepareInit(start, routeSteps)

        while (opModeInInit()) {
            routeRunner.updateInit()
            telemetry.addData(
                this::class.simpleName ?: "QualAuto",
                "$alliance (${poses::class.simpleName ?: "Custom"})"
            )
            telemetry.addData("Steps", routeSteps.size)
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
            routeRunner.run(routeSteps, flipForAlliance = flipForAlliance)
            routeRunner.holdUntilStopped()
        } finally {
            robot.stop()
        }
    }
}

@Autonomous(name = "Qual Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
class QualAutoRed : QualAuto(Alliance.RED, StandardPose)

@Autonomous(name = "Qual Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
class QualAutoBlue : QualAuto(Alliance.BLUE, StandardPose)
