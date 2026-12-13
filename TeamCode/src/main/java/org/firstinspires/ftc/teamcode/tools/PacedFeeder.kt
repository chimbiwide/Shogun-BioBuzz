package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.logging.ShotDetector

/**
 * Non-blocking one-ball-at-a-time feeder for TeleOp.
 *
 * Uses the same ShotDetector + reverse-pulse + flywheel-recovery logic as autonomous:
 *   1. Wait until the flywheel holds target speed (instant if already settled).
 *   2. Feed with intake + transfer until ShotDetector sees the flywheel RPM dip.
 *   3. Run a brief reverse pulse to keep the next ball from double-feeding.
 *   4. Brake transfer and wait for the flywheel to recover and settle before feeding the next ball.
 */
class PacedFeeder {
    enum class State { IDLE, WAIT_FOR_SPEED, FEEDING, REVERSE_PULSE, RECOVERING }

    var state: State = State.IDLE
        private set

    private val clock = ElapsedTime()
    private val stateTimer = ElapsedTime()
    private var detector = ShotDetector()
    private var atSpeedSince: Double? = null

    fun reset() {
        state = State.IDLE
        clock.reset()
        stateTimer.reset()
        detector = ShotDetector()
        atSpeedSince = null
    }

    /**
     * Call every loop (even when not shooting) so ShotDetector and flywheel settle tracking stay current.
     *
     * When [shootRequested] is true and [shooter].isOn is true, drives [intake] and [transfer]
     * one ball at a time and returns true. Otherwise resets to [State.IDLE] and returns false so
     * the caller can run its normal intake/outtake/stop logic.
     */
    fun update(
        shootRequested: Boolean,
        shooter: Shooter,
        intake: Intake,
        transfer: Transfer,
    ): Boolean {
        val now = clock.seconds()
        val flywheel = shooter.flywheel
        val feedingNow = (state == State.FEEDING)

        val shotDetected = detector.update(
            seconds = now,
            feeding = feedingNow,
            targetRpm = flywheel.targetRpm,
            rpm = flywheel.currentRpm(),
        )

        // Track how long the flywheel has continuously held target speed outside a shot dip.
        if (shooter.isOn && !detector.inDip && flywheel.isAtSpeed()) {
            if (atSpeedSince == null) {
                atSpeedSince = now
            }
        } else {
            atSpeedSince = null
        }

        if (!shootRequested || !shooter.isOn) {
            state = State.IDLE
            return false
        }

        when (state) {
            State.IDLE -> {
                if (isFlywheelSettled(now)) {
                    enter(State.FEEDING)
                } else {
                    enter(State.WAIT_FOR_SPEED)
                }
            }

            State.WAIT_FOR_SPEED -> {
                if (isFlywheelSettled(now) || stateTimer.seconds() >= RobotConstants.AUTO_SHOT_RECOVERY_TIMEOUT_SECONDS) {
                    enter(State.FEEDING)
                }
            }

            State.FEEDING -> {
                if (shotDetected) {
                    val next = if (RobotConstants.AUTO_SHOT_REVERSE_PULSE_SECONDS > 0.0) {
                        State.REVERSE_PULSE
                    } else {
                        State.RECOVERING
                    }
                    enter(next)
                }
            }

            State.REVERSE_PULSE -> {
                if (stateTimer.seconds() >= RobotConstants.AUTO_SHOT_REVERSE_PULSE_SECONDS) {
                    enter(State.RECOVERING)
                }
            }

            State.RECOVERING -> {
                val waitedEnough = stateTimer.seconds() >= RobotConstants.AUTO_SHOT_MIN_RECOVERY_SECONDS
                val timedOut = stateTimer.seconds() >= RobotConstants.AUTO_SHOT_RECOVERY_TIMEOUT_SECONDS
                if ((waitedEnough && isFlywheelSettled(now)) || timedOut) {
                    enter(State.FEEDING)
                }
            }
        }

        applyOutputs(intake, transfer)
        return true
    }

    private fun isFlywheelSettled(now: Double): Boolean {
        val since = atSpeedSince ?: return false
        return now - since >= RobotConstants.AUTO_SHOT_AT_SPEED_SETTLE_SECONDS
    }

    private fun enter(next: State) {
        state = next
        stateTimer.reset()
    }

    private fun applyOutputs(intake: Intake, transfer: Transfer) {
        when (state) {
            State.FEEDING -> {
                intake.intake()
                transfer.feed(RobotConstants.TRANSFER_AUTO_FEED_POWER)
            }
            State.REVERSE_PULSE -> {
                intake.stop()
                transfer.reverse()
            }
            State.IDLE, State.WAIT_FOR_SPEED, State.RECOVERING -> {
                intake.stop()
                transfer.stop()
            }
        }
    }
}
