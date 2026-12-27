package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.auto.Poses.AutoPose
import org.firstinspires.ftc.teamcode.game.Field

/**
 * Executes an ordered list of [AutoStep]s using [AutoRobot], [AutoNavigator], and [AutoActionRunner].
 */
class AutoRouteRunner(
    private val robot: AutoRobot,
    private val navigator: AutoNavigator = AutoNavigator(robot),
    private val actionRunner: AutoActionRunner = AutoActionRunner(robot),
    private val defaultInitHoodPosition: Double = AutoPose.DEFAULT_INIT_HOOD_POSITION,
) {

    private var initHoodPosition: Double = defaultInitHoodPosition

    /**
     * Configures the starting pose and moves the hood/turret during INIT while motors are off
     * and battery voltage is full.
     */
    fun prepareInit(startPose: Pose, steps: List<AutoStep>) {
        robot.setPose(startPose)
        robot.transfer.stop()
        robot.flower.goToInit()

        val firstShoot = steps.map { it.action }.filterIsInstance<AutoAction.SHOOT>().firstOrNull()
        initHoodPosition = firstShoot?.hood ?: defaultInitHoodPosition
        robot.applyShotOverrides(firstShoot?.rpm, initHoodPosition)

        // Set hood position before enabling PWM: calling setPwmEnable() first on a fresh REV Hub
        // servo channel gets NACKed (SERVO_NOT_CONFIG_BEFORE_ENABLED) while caching PWM as enabled
        // for 500 ms, which causes setPosition() to skip enabling PWM.
        robot.shooter.hood.forcePosition(initHoodPosition)
        robot.aimShooter(startPose)
        robot.enableHoodPwm()
    }

    /** Keeps the hood commanded to its init position while waiting in INIT. */
    fun updateInit() {
        robot.shooter.hood.setPosition(initHoodPosition)
    }

    /** Drives through [steps] in order (optionally flipping RED poses to the active alliance) and runs each action. */
    fun run(steps: List<AutoStep>, flipForAlliance: Boolean = true) {
        for ((index, step) in steps.withIndex()) {
            if (!robot.isActive()) break

            actionRunner.prepare(step.action)

            val stepPose = step.pose
            if (stepPose != null) {
                val target = if (flipForAlliance) Field.forAlliance(stepPose, robot.alliance) else stepPose
                val precise = step.action != AutoAction.NONE
                robot.status = "step ${index + 1}/${steps.size}: driving"
                navigator.driveTo(target, step.slow, step.intakeWhileDriving, precise = precise)
            }

            robot.status = "step ${index + 1}/${steps.size}: ${step.action::class.simpleName}"
            actionRunner.run(step.action)
        }
    }

    /** Keeps updating odometry, aiming, and telemetry until autonomous ends. */
    fun holdUntilStopped() {
        robot.status = "done"
        while (robot.isActive()) {
            robot.update()
        }
    }
}
