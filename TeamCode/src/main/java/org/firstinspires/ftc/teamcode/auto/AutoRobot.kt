package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.game.PoseStorage
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.LoopTimer
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer

/**
 * Hardware container and per-loop update coordinator for autonomous OpModes.
 *
 * Manages bulk caching, subsystem initialization, shooter aiming, throttled telemetry reporting,
 * active wait loops, and safe shutdown.
 */
class AutoRobot(
    hardwareMap: HardwareMap,
    private val telemetry: Telemetry,
    val alliance: Alliance,
    val isActive: () -> Boolean,
    private val useAutoAim: Boolean = false,
    private val blackboard: MutableMap<String, Any>? = null,
) {
    private val hubs: List<LynxModule> = hardwareMap.getAll(LynxModule::class.java)
    private val loopTimer = LoopTimer(RobotConstants.AUTO_TELEMETRY_INTERVAL_SECONDS)

    val follower: Follower = Constants.create(hardwareMap)
    val intake: Intake = Intake(hardwareMap)
    val transfer: Transfer = Transfer(hardwareMap)
    val shooter: Shooter = Shooter(hardwareMap)
    val flower: Flower = Flower(hardwareMap)
    val hive: HiveTracker = HiveTracker(alliance)

    var status: String = "init"

    init {
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }
    }

    fun pose(): Pose = follower.pose()

    fun setPose(pose: Pose) {
        follower.setPose(pose)
    }

    fun resetPose(pose: Pose) {
        follower.setPose(pose)
        follower.update()
    }

    fun applyShotOverrides(rpm: Double?, hood: Double?) {
        shooter.hoodOverride = hood
        shooter.rpmOverride = rpm
    }

    fun enableHoodPwm() {
        (shooter.hood.servo as? ServoImplEx)?.setPwmEnable()
    }

    fun aimShooter(pose: Pose) {
        if (useAutoAim) {
            shooter.aimAt(pose, hive.target(), hive.upCell)
        } else {
            shooter.aimStraight(RobotConstants.MANUAL_DISTANCE_INCHES)
        }
    }

    /** Clears bulk caches, updates odometry/follower, aims the shooter, saves pose, and pushes throttled telemetry. */
    fun update() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }
        val now = System.nanoTime()
        loopTimer.tick(now)

        follower.update()
        val pose = follower.pose()

        aimShooter(pose)
        PoseStorage.save(pose, hive.upCell, blackboard)

        if (loopTimer.shouldUpdateTelemetry(now)) {
            telemetry.addData("Status", status)
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f".format(pose.x(), pose.y(), Math.toDegrees(pose.heading())))
            telemetry.addData(
                "Flywheel",
                "%.0f / %.0f rpm [%s, v=%.2f] | hood %.2f".format(
                    shooter.flywheel.currentRpm(),
                    shooter.flywheel.targetRpm,
                    shooter.flywheel.mode,
                    shooter.flywheel.voltageScale,
                    shooter.hood.position,
                )
            )
            telemetry.addData("Loop", "%.1f ms (%.0f Hz) | %.1f V".format(loopTimer.loopMs, loopTimer.loopHz, shooter.battery.volts))
            telemetry.update()
        }
    }

    /** Waits for [seconds] while keeping odometry, aiming, and telemetry updated. */
    fun waitSeconds(seconds: Double) {
        val timer = ElapsedTime()
        while (isActive() && timer.seconds() < seconds) {
            update()
        }
    }

    /** Stops all actuators and clears any active follower path state. */
    fun stop() {
        shooter.isOn = false
        shooter.flywheel.setRpm(0.0)
        intake.stop()
        transfer.stop()
        follower.stop()
        follower.update()
    }
}
