package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.api.Paths
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.game.PoseStorage
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import kotlin.math.abs

/*
 * Lean waypoint-based autonomous.
 * Drives through AutoPoses.steps in order, running each step's AutoAction upon arrival.
 * Edit AutoPoses.kt to customize the startPose and steps list.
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
    protected open val startPose: Pose
        get() = AutoPoses.startPose

    /** Ordered list of poses to visit and actions to run at each pose (written for RED). */
    protected open fun steps(): List<AutoStep> = AutoPoses.steps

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

        // Move hood (and turret) once during INIT while motors are off and battery voltage is full.
        val firstShoot = steps().map { it.action }.filterIsInstance<AutoAction.SHOOT>().firstOrNull()
        if (firstShoot != null) {
            shooter.hoodOverride = firstShoot.hood
            shooter.rpmOverride = firstShoot.rpm
        }
        (shooter.hood.servo as? ServoImplEx)?.setPwmEnable()
        aimShooter(start)

        while (opModeInInit()) {
            telemetry.addData("QualAuto", alliance)
            telemetry.addData("Steps", steps().size)
            telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f".format(start.x(), start.y(), Math.toDegrees(start.heading())))
            telemetry.addData("Hood", "target %.2f | servo %.2f".format(shooter.hood.position, shooter.hood.servo.position))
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
                // Pre-apply the step's hood/RPM overrides before driving so the hood moves straight
                // to the target position instead of going to ShotTable's default (0.48) first.
                if (step.action is AutoAction.SHOOT) {
                    shooter.hoodOverride = step.action.hood
                    shooter.rpmOverride = step.action.rpm
                }

                val stepPose = step.pose
                if (stepPose != null) {
                    val target = Field.forAlliance(stepPose, alliance)
                    status = "step ${index + 1}/${route.size}: driving"
                    driveTo(target, step.slow, step.intakeWhileDriving)
                }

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
        val holding = Field.distance(here, target) < 2.0
        if (holding) {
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
            if ((holding || !follower.isBusy()) && isCloseTo(target)) break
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
                (shooter.hood.servo as? ServoImplEx)?.setPwmEnable()

                // Give the hood servo time to finish moving before the flywheel pulls startup current.
                shooter.isOn = false
                waitWhileUpdating(0.35)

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

    private fun aimShooter(pose: Pose) {
        if (AutoPoses.useAutoAim) {
            shooter.aimAt(pose, hive.target())
        } else {
            shooter.aimStraight(RobotConstants.MANUAL_DISTANCE_INCHES)
        }
    }

    private fun updateRobot() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }
        follower.update()
        val pose = follower.pose()

        aimShooter(pose)
        PoseStorage.save(pose, hive.upCell)

        telemetry.addData("Status", status)
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f".format(pose.x(), pose.y(), Math.toDegrees(pose.heading())))
        telemetry.addData("Flywheel", "%.0f / %.0f rpm | hood %.2f (servo %.2f)".format(
            shooter.flywheel.currentRpm(), shooter.flywheel.targetRpm, shooter.hood.position, shooter.hood.servo.position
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
