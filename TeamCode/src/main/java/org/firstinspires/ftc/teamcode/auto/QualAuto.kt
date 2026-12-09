package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.game.PoseStorage
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import kotlin.math.abs

/** Action to run once the robot arrives at an AutoStep pose. */
sealed class AutoAction {
    object NONE : AutoAction()

    /**
     * Spin up and feed POLLEN.
     * Pass rpm / hood to override ShotTable, or leave null to use ShotTable for the distance.
     */
    data class SHOOT(
        val rpm: Double? = 1500.0,
        val hood: Double? = Hood.START_POSITION,
        val spinUpSeconds: Double = 1.0,
        val feedSeconds: Double = RobotConstants.FEED_SECONDS,
    ) : AutoAction()

    /** Hold position and run intake for this many seconds. */
    data class INTAKE(val seconds: Double = RobotConstants.AUTO_GARDEN_INTAKE_SECONDS) : AutoAction()

    /** Flip the flower servo once. */
    object FLIP_FLOWER : AutoAction()

    /** Hold position for this many seconds. */
    data class WAIT(val seconds: Double) : AutoAction()
}

/**
 * One waypoint in QualAuto.
 * Poses are written for RED; BLUE automatically flips them via Field.forAlliance().
 */
data class AutoStep(
    val pose: Pose,
    val action: AutoAction = AutoAction.NONE,
    val slow: Boolean = false,
    val intakeWhileDriving: Boolean = false,
)

/*
 * Lean waypoint-based autonomous.
 * Drives through steps() in order, running each step's AutoAction upon arrival.
 * Edit startPose and steps() below to change the route.
 */
abstract class QualAuto(private val alliance: Alliance) : LinearOpMode() {
    private lateinit var hubs: List<LynxModule>
    private lateinit var follower: Follower
    private lateinit var intake: Intake
    private lateinit var transfer: Transfer
    private lateinit var shooter: Shooter
    private lateinit var flower: Flower
    private lateinit var hive: HiveTracker

    private var status = "init"

    /** Starting pose (written for RED; BLUE flips automatically). */
    protected open val startPose: Pose = AutoPoses.AUDIENCE_START

    /** Ordered list of poses to visit and actions to run at each pose (written for RED). */
    protected open fun steps(): List<AutoStep> = listOf(
        AutoStep(AutoPoses.AUDIENCE_START, action = AutoAction.SHOOT()),
        AutoStep(AutoPoses.LEAVE_AUDIENCE_WALL),
        AutoStep(AutoPoses.GARDEN_APPROACH),
        AutoStep(AutoPoses.GARDEN_PICKUP, action = AutoAction.INTAKE(), slow = true, intakeWhileDriving = true),
        AutoStep(AutoPoses.GARDEN_BACK_OFF),
        AutoStep(AutoPoses.SHOOT_AUDIENCE_SIDE, action = AutoAction.SHOOT()),
        AutoStep(AutoPoses.LANE_AUDIENCE_SIDE),
        AutoStep(AutoPoses.PARK_MIDDLE_LINE_UP),
        AutoStep(AutoPoses.PARK_MIDDLE),
    )

    override fun runOpMode() {
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }

        follower = Constants.create(hardwareMap)
        intake = Intake(hardwareMap)
        transfer = Transfer(hardwareMap)
        shooter = Shooter(hardwareMap)
        flower = Flower(hardwareMap)
        hive = HiveTracker(alliance)

        val start = Field.forAlliance(startPose, alliance)
        follower.setPose(start)
        transfer.stop()

        while (opModeInInit()) {
            telemetry.addData("QualAuto", alliance)
            telemetry.addData("Steps", steps().size)
            telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f".format(start.x(), start.y(), Math.toDegrees(start.heading())))
            telemetry.update()
            sleep(20)
        }
        if (isStopRequested) return

        // Set start pose again after START so Pinpoint does not miss it while calibrating.
        follower.setPose(start)
        follower.update()

        try {
            val route = steps()
            for ((index, step) in route.withIndex()) {
                if (!opModeIsActive()) break
                val target = Field.forAlliance(step.pose, alliance)

                status = "step ${index + 1}/${route.size}: driving"
                driveTo(target, step.slow, step.intakeWhileDriving)

                status = "step ${index + 1}/${route.size}: ${step.action::class.simpleName}"
                runAction(step.action)
            }

            status = "done"
            while (opModeIsActive()) {
                updateRobot()
            }
        } finally {
            shooter.isOn = false
            shooter.flywheel.setRpm(0.0)
            intake.stop()
            transfer.stop()
            follower.stop()
            follower.update()
        }
    }

    private fun driveTo(target: Pose, slow: Boolean, intakeWhileDriving: Boolean) {
        val here = follower.pose()
        if (Field.distance(here, target) < 2.0) {
            follower.hold(target)
        } else {
            // Pedro 3.0.0: use .constant() on Paths.line (do not use .linear()).
            var path = Paths.line(here, target).constant(target.heading())
            if (slow) {
                path = path.with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.AUTO_SLOW_SPEED))
            }
            follower.follow(path)
        }

        if (intakeWhileDriving) {
            intake.intake()
            transfer.reverse()
        }

        val timer = ElapsedTime()
        while (opModeIsActive() && timer.seconds() < RobotConstants.AUTO_PATH_TIMEOUT_SECONDS) {
            updateRobot()
            if (!follower.isBusy() && isCloseTo(target)) break
        }
        if (follower.isBusy()) {
            follower.hold(follower.pose())
        }
        if (intakeWhileDriving) {
            intake.stop()
            transfer.stop()
        }
    }

    private fun runAction(action: AutoAction) {
        when (action) {
            AutoAction.NONE -> {}

            is AutoAction.SHOOT -> {
                shooter.rpmOverride = action.rpm
                shooter.hoodOverride = action.hood
                shooter.isOn = true

                waitWhileUpdating(action.spinUpSeconds)

                intake.intake()
                transfer.feed()
                waitWhileUpdating(action.feedSeconds)

                intake.stop()
                transfer.stop()
                shooter.isOn = false
            }

            is AutoAction.INTAKE -> {
                intake.intake()
                transfer.reverse()
                waitWhileUpdating(action.seconds)
                intake.stop()
                transfer.stop()
            }

            AutoAction.FLIP_FLOWER -> {
                flower.flip()
                updateRobot()
            }

            is AutoAction.WAIT -> {
                waitWhileUpdating(action.seconds)
            }
        }
    }

    private fun waitWhileUpdating(seconds: Double) {
        val timer = ElapsedTime()
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot()
        }
    }

    private fun updateRobot() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }
        follower.update()
        val pose = follower.pose()

        shooter.aimAt(pose, hive.target())
        PoseStorage.save(pose, hive.upCell)

        telemetry.addData("Status", status)
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f".format(pose.x(), pose.y(), Math.toDegrees(pose.heading())))
        telemetry.addData("Flywheel", "%.0f / %.0f rpm | hood %.2f".format(
            shooter.flywheel.currentRpm(), shooter.flywheel.targetRpm, shooter.hood.position
        ))
        telemetry.update()
    }

    private fun isCloseTo(target: Pose): Boolean {
        val pose = follower.pose()
        val headingError = Math.toDegrees(abs(Angle.normalizeSigned(target.heading() - pose.heading())))
        return Field.distance(pose, target) < 2.0 && headingError < 3.0
    }
}

@Autonomous(name = "Qual Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
class QualAutoRed : QualAuto(Alliance.RED)

@Autonomous(name = "Qual Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
class QualAutoBlue : QualAuto(Alliance.BLUE)
