package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConstants

/**
 * The adjustable hood changes how steep the POLLEN fly out of the shooter. Ported from Shogun-Decode Hood.java.
 *
 *   setPosition(0.5) ....... the servo goes to 0.5, kept inside the safe range (START_POSITION to END_POSITION)
 *   setServoPosition(0.5) .. the servo goes to 0.5, ANY position 0 to 1 (only for finding the safe range)
 *   servo .................. the SDK servo itself
 */
class Hood(hardwareMap: HardwareMap) {
    companion object {
        const val START_POSITION = 1.0
        const val END_POSITION = 0.3
        const val SPEED = 1.0
        const val TRIGGER_DEADBAND = 0.05
        private val LOWER = minOf(START_POSITION, END_POSITION)
        private val UPPER = maxOf(START_POSITION, END_POSITION)
    }

    val servo: Servo = hardwareMap.get(Servo::class.java, RobotConstants.HOOD_SERVO)
    private val servoCache = ServoPositionCache(RobotConstants.SERVO_WRITE_CACHE_DELTA)

    /** The servo position we last sent. Nothing is sent until you call a function below (nothing moves in INIT). */
    var position = START_POSITION
        private set

    /** Send this position, kept inside the safe range: past it, the small gear can jump off the hood's gear. */
    fun setPosition(newPosition: Double) {
        send(newPosition.coerceIn(LOWER, UPPER))
    }

    /** Send any position 0 to 1, ignoring the safe range. Only for tuning (Test TeleOp, Shooter Tuner). */
    fun setServoPosition(rawPosition: Double) {
        send(rawPosition.coerceIn(0.0, 1.0))
    }

    /** Triggers move the hood: right trigger toward END_POSITION, left trigger back toward START_POSITION. */
    fun update(dt: Double, leftTrigger: Double, rightTrigger: Double) {
        val l = if (leftTrigger > TRIGGER_DEADBAND) leftTrigger else 0.0
        val r = if (rightTrigger > TRIGGER_DEADBAND) rightTrigger else 0.0
        val towardEnd = if (END_POSITION > START_POSITION) 1.0 else -1.0
        setPosition(position + (r - l) * towardEnd * SPEED * dt)
    }

    fun goToStartup() {
        setPosition(START_POSITION)
    }

    /**
     * The hood angle in degrees, a straight line between the two angles measured in RobotConstants
     * (START_POSITION ↔ HOOD_DEGREES_AT_MAX_POSITION, END_POSITION ↔ HOOD_DEGREES_AT_MIN_POSITION). NaN until measured.
     */
    fun angleDegrees(): Double {
        val fraction = (position - LOWER) / (UPPER - LOWER)
        val angleRange = RobotConstants.HOOD_DEGREES_AT_MAX_POSITION - RobotConstants.HOOD_DEGREES_AT_MIN_POSITION
        return RobotConstants.HOOD_DEGREES_AT_MIN_POSITION + fraction * angleRange
    }

    /** Forces a direct servo write bypassing the write cache (useful before/after PWM enable in INIT). */
    fun forcePosition(newPosition: Double) {
        val clamped = newPosition.coerceIn(LOWER, UPPER)
        position = clamped
        servoCache.forceWrite(servo, clamped)
    }

    private fun send(newPosition: Double) {
        position = newPosition
        servoCache.write(servo, newPosition)
    }
}
