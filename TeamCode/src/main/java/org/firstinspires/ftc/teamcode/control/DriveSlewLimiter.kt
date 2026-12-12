package org.firstinspires.ftc.teamcode.control

import com.pedropathing.drivetrain.DrivePowers
import org.firstinspires.ftc.teamcode.RobotConstants
import kotlin.math.abs
import kotlin.math.sign

/**
 * Limits how quickly robot-frame forward and strafe drive powers can accelerate or decelerate.
 *
 * Keeping Mecanum `manualBrakeMode = true` while ramping power down smoothly prevents the robot
 * from pitching/tilting on sudden stops without letting it coast freely in FLOAT mode.
 *
 * All rates are in drive-power units per second (e.g. `3.0` ramps from `1.0` to `0.0` in ~0.33 s).
 * Pass a non-positive or non-finite rate to disable limiting on that direction.
 */
class DriveSlewLimiter(
    private val forwardAccelRate: Double = RobotConstants.TELEOP_FORWARD_ACCEL_RATE,
    private val forwardDecelRate: Double = RobotConstants.TELEOP_FORWARD_DECEL_RATE,
    private val strafeAccelRate: Double = RobotConstants.TELEOP_STRAFE_ACCEL_RATE,
    private val strafeDecelRate: Double = RobotConstants.TELEOP_STRAFE_DECEL_RATE,
) {
    private var currentForward = 0.0
    private var currentStrafe = 0.0

    fun limit(target: DrivePowers, dtSeconds: Double): DrivePowers {
        currentForward = limitAxis(currentForward, target.forward(), forwardAccelRate, forwardDecelRate, dtSeconds)
        currentStrafe = limitAxis(currentStrafe, target.strafe(), strafeAccelRate, strafeDecelRate, dtSeconds)
        return DrivePowers(currentForward, currentStrafe, target.turn())
    }

    fun reset() {
        currentForward = 0.0
        currentStrafe = 0.0
    }

    private fun limitAxis(
        current: Double,
        target: Double,
        accelRate: Double,
        decelRate: Double,
        dt: Double,
    ): Double {
        if (dt <= 0.0) return current
        if (abs(target - current) < 1e-9) return target

        val accelerating = (current == 0.0) || (sign(target) == sign(current) && abs(target) > abs(current))
        if (accelerating) {
            return moveToward(current, target, accelRate, dt)
        }

        // Reversing direction: decelerate to 0 first, then accelerate in the new direction.
        if (current * target < 0.0) {
            val unlimitedDecel = decelRate <= 0.0 || !decelRate.isFinite()
            if (unlimitedDecel) {
                return moveToward(0.0, target, accelRate, dt)
            }
            val maxDecelStep = decelRate * dt
            if (abs(current) > maxDecelStep) {
                return current - sign(current) * maxDecelStep
            }
            val remainingDt = dt - abs(current) / decelRate
            return moveToward(0.0, target, accelRate, remainingDt)
        }

        // Slowing down toward 0 (or to a smaller power in the same direction).
        return moveToward(current, target, decelRate, dt)
    }

    private fun moveToward(current: Double, target: Double, rate: Double, dt: Double): Double {
        if (rate <= 0.0 || !rate.isFinite()) return target
        val maxStep = rate * dt
        val delta = target - current
        return if (abs(delta) <= maxStep) target else current + sign(delta) * maxStep
    }
}
