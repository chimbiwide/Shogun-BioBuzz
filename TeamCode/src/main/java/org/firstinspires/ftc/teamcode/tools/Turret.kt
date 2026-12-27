package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign

/**
 * The turntable that points the shooter. Two servos turn the same gear, so both always get the same position.
 *
 * What you send is what the servos get, right away. Nothing is slowed down or changed on the way, except
 * that positions are kept between 0 and 1.
 *   setServoPosition(0.5) ... both servos go to 0.5
 *   setAngle(-90.0) ......... the same thing in degrees (0 = shooter straight forward, positive = LEFT)
 *   servo1, servo2 .......... the SDK servos themselves, if you need anything else
 *
 * A servo cannot tell us where it really is. servoPosition / angleDegrees are what we SENT.
 */
class Turret(hardwareMap: HardwareMap) {
    val servo1: Servo = hardwareMap.get(Servo::class.java, RobotConstants.TURRET_SERVO_1)
    val servo2: Servo = hardwareMap.get(Servo::class.java, RobotConstants.TURRET_SERVO_2)

    /** The servo position we last sent to both servos (0 to 1). Nothing is sent until you call a set function. */
    var servoPosition = RobotConstants.TURRET_POSITION_AT_0_DEGREES
        private set

    /** The angle we last sent, in degrees. */
    val angleDegrees: Double
        get() = positionToAngle(servoPosition)

    /** The furthest the turret can turn to the right and to the left: where servo positions 0 and 1 point. */
    val minDegrees = min(positionToAngle(0.0), positionToAngle(1.0))
    val maxDegrees = max(positionToAngle(0.0), positionToAngle(1.0))

    /** The middle of the turret's range: the direction where it has the most room to turn both ways. */
    val middleDegrees = (minDegrees + maxDegrees) / 2.0

    // For isSettled() and speed limiting (TURRET_SPEED_SCALE): where we want to end up, and timers.
    private val servo1Cache = ServoPositionCache(RobotConstants.SERVO_WRITE_CACHE_DELTA)
    private val servo2Cache = ServoPositionCache(RobotConstants.SERVO_WRITE_CACHE_DELTA)
    private var targetServoPosition = RobotConstants.TURRET_POSITION_AT_0_DEGREES
    private val stepTimer = ElapsedTime()
    private var hasStepped = false
    private val moveTimer = ElapsedTime()
    private var moveSeconds = 0.0

    init {
        // Only sets the direction. Nothing may move during INIT.
        // ay keke
        if (RobotConstants.TURRET_SERVO_2_REVERSED) {
            servo2.direction = Servo.Direction.REVERSE
        }
    }

    /** Send this servo position (0 to 1) to both servos (rate-limited when TURRET_SPEED_SCALE < 1.0). */
    fun setServoPosition(position: Double) {
        val wanted = position.coerceIn(0.0, 1.0)
        targetServoPosition = wanted

        val speedScale = RobotConstants.TURRET_SPEED_SCALE.coerceIn(0.05, 1.0)
        val newPosition = if (speedScale >= 1.0) {
            hasStepped = false
            wanted
        } else {
            val dt = if (!hasStepped) {
                hasStepped = true
                stepTimer.reset()
                0.02
            } else {
                val elapsed = stepTimer.seconds()
                stepTimer.reset()
                elapsed.coerceIn(0.0, 0.1)
            }
            val maxDegrees = RobotConstants.TURRET_DEGREES_PER_SECOND * speedScale * dt
            val maxStep = abs(positionPerDegree()) * maxDegrees
            val delta = wanted - servoPosition
            if (abs(delta) <= maxStep) wanted else servoPosition + sign(delta) * maxStep
        }

        // How long until the turret gets there: what is left of the last move, plus this move.
        val stillMoving = (moveSeconds - moveTimer.seconds()).coerceAtLeast(0.0)
        val degreesToTurn = abs(positionToAngle(newPosition) - angleDegrees)
        moveSeconds = stillMoving + degreesToTurn / RobotConstants.TURRET_DEGREES_PER_SECOND
        moveTimer.reset()

        servoPosition = newPosition
        servo1Cache.write(servo1, newPosition)
        servo2Cache.write(servo2, newPosition)
    }

    /** Point the turret this way (degrees). Past an end of the servo, it stops at that end. */
    fun setAngle(degrees: Double) {
        setServoPosition(angleToPosition(degrees.coerceIn(minDegrees, maxDegrees)))
    }

    /**
     * A guess: true once the turret has had time to get where we sent it, turning at
     * TURRET_DEGREES_PER_SECOND. It does not measure anything.
     */
    fun isSettled(): Boolean {
        return abs(targetServoPosition - servoPosition) <= 1e-4 && moveTimer.seconds() >= moveSeconds
    }

    /** True if the turret can point this way without going past the ends of the servo. */
    fun canReach(degrees: Double): Boolean {
        // The tiny extra stops rounding (180.0000001) from saying "cannot reach" right at an end.
        return degrees >= minDegrees - 1e-6 && degrees <= maxDegrees + 1e-6
    }

    /**
     * Every direction can be written many ways (-170 degrees is the same as 190). This picks the one to use,
     * starting from angleDegrees (where we last sent the turret). It only does math: it does not move the turret.
     *  1. The way closest to where the turret is now, if the turret can reach it.
     *  2. Otherwise the other way round (a full swing), if the turret can reach that AND the target is more than
     *     TURRET_WRAP_MARGIN_DEGREES past the end (so it does not swing back and forth right at the end).
     *  3. Otherwise it stays: setAngle stops the turret at its end. That happens when the target is just past
     *     an end, or in the few degrees the turret cannot point at all (see RobotConstants).
     */
    fun closestAngle(degrees: Double): Double {
        // Add or take away whole turns until it is within half a turn of where the turret is now.
        val closest = degrees - 360.0 * Math.round((degrees - angleDegrees) / 360.0)
        if (canReach(closest)) return closest

        val otherWay = if (closest > maxDegrees) closest - 360.0 else closest + 360.0
        val pastTheEnd = if (closest > maxDegrees) closest - maxDegrees else minDegrees - closest
        if (canReach(otherWay) && pastTheEnd > RobotConstants.TURRET_WRAP_MARGIN_DEGREES) return otherWay
        return closest
    }

    /**
     * Degrees -> servo position: a straight line through the two calibration points in RobotConstants.
     * With 0.1 at 0 degrees and 0.61 at -180 degrees: -90 degrees (straight right) -> 0.1 + 0.51 / 2 = 0.355.
     */
    fun angleToPosition(degrees: Double): Double {
        return RobotConstants.TURRET_POSITION_AT_0_DEGREES + degrees * positionPerDegree()
    }

    /** Servo position -> degrees (the other way round). */
    fun positionToAngle(position: Double): Double {
        return (position - RobotConstants.TURRET_POSITION_AT_0_DEGREES) / positionPerDegree()
    }

    private fun positionPerDegree(): Double {
        return (RobotConstants.TURRET_POSITION_AT_CALIBRATION - RobotConstants.TURRET_POSITION_AT_0_DEGREES) /
            RobotConstants.TURRET_CALIBRATION_DEGREES
    }
}
