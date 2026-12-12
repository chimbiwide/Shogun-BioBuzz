package org.firstinspires.ftc.teamcode.auto

/**
 * Executes [AutoAction] commands against an [AutoRobot].
 */
class AutoActionRunner(private val robot: AutoRobot) {

    /**
     * Pre-applies any shooter overrides needed for [action] before driving so the hood moves
     * straight to the target position instead of going to ShotTable's default first.
     */
    fun prepare(action: AutoAction) {
        if (action is AutoAction.SHOOT) {
            robot.applyShotOverrides(action.rpm, action.hood)
        }
    }

    /** Runs [action] to completion (or until the OpMode stops). */
    fun run(action: AutoAction) {
        when (action) {
            AutoAction.NONE -> {}
            is AutoAction.SHOOT -> shoot(action)
            is AutoAction.INTAKE -> intake(action)
            AutoAction.FLIP_FLOWER -> flipFlower()
            is AutoAction.WAIT -> robot.waitSeconds(action.seconds)
        }
    }

    private fun shoot(action: AutoAction.SHOOT) {
        robot.applyShotOverrides(action.rpm, action.hood)
        robot.enableHoodPwm()

        // Give the hood servo time to finish moving before the flywheel pulls startup current.
        robot.shooter.isOn = false
        robot.waitSeconds(HOOD_SETTLE_SECONDS)

        robot.shooter.isOn = true
        robot.waitSeconds(action.spinUpSeconds)

        // robot.intake.intake()
        robot.transfer.feed()
        robot.waitSeconds(action.feedSeconds)

        robot.intake.stop()
        robot.transfer.stop()
        robot.shooter.isOn = false
    }

    private fun intake(action: AutoAction.INTAKE) {
        robot.intake.intake()
        robot.transfer.reverse()
        robot.waitSeconds(action.seconds)
        robot.intake.stop()
        robot.transfer.stop()
    }

    private fun flipFlower() {
        robot.flower.flip()
        robot.update()
    }

    companion object {
        private const val HOOD_SETTLE_SECONDS = 0.35
    }
}
