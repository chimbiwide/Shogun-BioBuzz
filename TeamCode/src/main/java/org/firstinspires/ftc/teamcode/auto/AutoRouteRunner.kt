package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.game.Field

/**
 * Executes an ordered list of [AutoStep]s using [AutoRobot], [AutoNavigator], and [AutoActionRunner].
 */
class AutoRouteRunner(
    private val robot: AutoRobot,
    private val navigator: AutoNavigator = AutoNavigator(robot),
    private val actionRunner: AutoActionRunner = AutoActionRunner(robot),
) {

    /**
     * Configures the starting pose and moves the hood/turret once during INIT while motors are off
     * and battery voltage is full.
     */
    fun prepareInit(startPose: Pose, steps: List<AutoStep>) {
        robot.setPose(startPose)
        robot.transfer.stop()
        robot.flower.goToInit()

        val firstShoot = steps.map { it.action }.filterIsInstance<AutoAction.SHOOT>().firstOrNull()
        if (firstShoot != null) {
            actionRunner.prepare(firstShoot)
        }
        robot.enableHoodPwm()
        robot.aimShooter(startPose)
    }

    /** Drives through [steps] in order (flipping RED poses to the active alliance) and runs each action. */
    fun run(steps: List<AutoStep>) {
        for ((index, step) in steps.withIndex()) {
            if (!robot.isActive()) break

            actionRunner.prepare(step.action)

            val stepPose = step.pose
            if (stepPose != null) {
                val target = Field.forAlliance(stepPose, robot.alliance)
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
