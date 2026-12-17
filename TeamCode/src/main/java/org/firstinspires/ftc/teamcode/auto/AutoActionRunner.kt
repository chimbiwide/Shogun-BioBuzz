package org.firstinspires.ftc.teamcode.auto

import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.logging.ShotDetector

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
        if (action.balls <= 0) return

        robot.applyShotOverrides(action.rpm, action.hood)
        robot.intake.stop()
        robot.transfer.stop()

        try {
            // Give the hood servo time to finish moving before the flywheel pulls startup current.
            robot.status = "shoot: settling hood"
            robot.shooter.isOn = false
            robot.aimShooter(robot.pose())
            robot.enableHoodPwm()
            robot.waitSeconds(HOOD_SETTLE_SECONDS)

            val clock = ElapsedTime()
            val detector = ShotDetector()

            // Spin up until the flywheel holds target speed (or spinUpSeconds timeout).
            robot.status = "shoot: spinning up"
            robot.shooter.isOn = true
            waitForFlywheelSpeed(clock, detector, action.spinUpSeconds)

            var shotsFired = 0
            while (robot.isActive() && shotsFired < action.balls) {
                val ballNumber = shotsFired + 1

                // Feed with intake + transfer until ShotDetector sees the flywheel RPM dip from a launch.
                robot.status = "shoot $ballNumber/${action.balls}: feeding"
                val shotDetected = feedUntilShot(clock, detector, action.feedTimeoutSeconds)
                if (!shotDetected) {
                    robot.intake.stop()
                    robot.transfer.stop()
                    break
                }

                shotsFired += 1

                // Tiny reverse pulse right after launch to hold the next ball back from the flywheel.
                robot.status = "shoot $ballNumber/${action.balls}: reverse pulse"
                shotsFired += reversePulse(clock, detector, action.reversePulseSeconds)

                // Let the flywheel recover back to target RPM before feeding the next ball.
                if (shotsFired < action.balls) {
                    robot.status = "shoot $ballNumber/${action.balls}: recovering"
                    shotsFired += waitForFlywheelSpeed(
                        clock = clock,
                        detector = detector,
                        timeoutSeconds = action.recoveryTimeoutSeconds,
                        minWaitSeconds = action.minRecoverySeconds,
                    )
                }
            }
        } finally {
            robot.intake.stop()
            robot.transfer.stop()
            robot.shooter.isOn = false
        }
    }

    /** Feeds POLLEN with intake + transfer until ShotDetector detects a launch dip or [timeoutSeconds] elapses. */
    private fun feedUntilShot(
        clock: ElapsedTime,
        detector: ShotDetector,
        timeoutSeconds: Double,
    ): Boolean {
        robot.intake.intake()
        robot.transfer.feed(RobotConstants.TRANSFER_AUTO_FEED_POWER)
        val timer = ElapsedTime()
        while (robot.isActive() && timer.seconds() < timeoutSeconds) {
            robot.update()
            val flywheel = robot.shooter.flywheel
            val shotDetected = detector.update(
                seconds = clock.seconds(),
                feeding = true,
                targetRpm = flywheel.targetRpm,
                rpm = flywheel.currentRpm(),
            )
            if (shotDetected) {
                robot.intake.stop()
                return true
            }
        }
        robot.intake.stop()
        return false
    }

    /** Briefly reverses the transfer then brakes it to keep the next ball from double-feeding. */
    private fun reversePulse(
        clock: ElapsedTime,
        detector: ShotDetector,
        durationSeconds: Double,
    ): Int {
        var extraShots = 0
        if (durationSeconds > 0.0) {
            robot.transfer.reverse()
            val timer = ElapsedTime()
            while (robot.isActive() && timer.seconds() < durationSeconds) {
                robot.update()
                val flywheel = robot.shooter.flywheel
                val shotDetected = detector.update(
                    seconds = clock.seconds(),
                    feeding = false,
                    targetRpm = flywheel.targetRpm,
                    rpm = flywheel.currentRpm(),
                )
                if (shotDetected) {
                    extraShots += 1
                }
            }
        }
        robot.transfer.stop()
        return extraShots
    }

    /** Waits at least [minWaitSeconds] and until ShotDetector is re-armed and the flywheel holds target RPM. */
    private fun waitForFlywheelSpeed(
        clock: ElapsedTime,
        detector: ShotDetector,
        timeoutSeconds: Double,
        minWaitSeconds: Double = 0.0,
    ): Int {
        var extraShots = 0
        val timer = ElapsedTime()
        var atSpeedSince: Double? = null

        while (robot.isActive() && timer.seconds() < timeoutSeconds) {
            robot.update()
            val now = clock.seconds()
            val flywheel = robot.shooter.flywheel
            val shotDetected = detector.update(
                seconds = now,
                feeding = false,
                targetRpm = flywheel.targetRpm,
                rpm = flywheel.currentRpm(),
            )
            if (shotDetected) {
                extraShots += 1
            }

            if (!detector.inDip && flywheel.isAtSpeed()) {
                val since = atSpeedSince
                if (since == null) {
                    atSpeedSince = now
                } else if (
                    timer.seconds() >= minWaitSeconds &&
                    now - since >= RobotConstants.AUTO_SHOT_AT_SPEED_SETTLE_SECONDS
                ) {
                    break
                }
            } else {
                atSpeedSince = null
            }
        }
        return extraShots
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
