package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.Servo
import kotlin.math.abs

/**
 * Delta write-cache for DC motors (modeled on 772 Golden Dragons & 23511 Seattle Solvers).
 *
 * Skips redundant Lynx I2C/USB writes when commanded power changes by less than [tolerance],
 * while always flushing exact boundary commands (`0.0`, `1.0`, `-1.0`) when they differ from
 * the last written value so stop/full-power commands are never dropped.
 */
class MotorPowerCache(private val tolerance: Double = DEFAULT_TOLERANCE) {
    var lastWritten: Double = Double.NaN
        private set

    fun shouldWrite(rawPower: Double): Boolean {
        val power = rawPower.coerceIn(-1.0, 1.0)
        if (lastWritten.isNaN()) return true
        val isBoundary = power == 0.0 || power == 1.0 || power == -1.0
        if (isBoundary && power != lastWritten) return true
        return abs(power - lastWritten) >= tolerance
    }

    fun write(motor: DcMotorSimple, rawPower: Double): Boolean {
        val power = rawPower.coerceIn(-1.0, 1.0)
        if (!shouldWrite(power)) return false
        lastWritten = power
        motor.power = power
        return true
    }

    fun reset() {
        lastWritten = Double.NaN
    }

    companion object {
        const val DEFAULT_TOLERANCE = 0.005
    }
}

/**
 * Delta write-cache for positional servos (modeled on 772 Golden Dragons & 23511 Seattle Solvers).
 *
 * Skips redundant Lynx servo writes when commanded position changes by less than [tolerance],
 * while always flushing exact endpoints (`0.0`, `1.0`) when they differ from the last written value.
 */
class ServoPositionCache(private val tolerance: Double = DEFAULT_TOLERANCE) {
    var lastWritten: Double = Double.NaN
        private set

    fun shouldWrite(rawPosition: Double): Boolean {
        val position = rawPosition.coerceIn(0.0, 1.0)
        if (lastWritten.isNaN()) return true
        val isEndpoint = position == 0.0 || position == 1.0
        if (isEndpoint && position != lastWritten) return true
        return abs(position - lastWritten) >= tolerance
    }

    fun write(servo: Servo, rawPosition: Double): Boolean {
        val position = rawPosition.coerceIn(0.0, 1.0)
        if (!shouldWrite(position)) return false
        lastWritten = position
        servo.position = position
        return true
    }

    fun forceWrite(servo: Servo, rawPosition: Double) {
        val position = rawPosition.coerceIn(0.0, 1.0)
        lastWritten = position
        servo.position = position
    }

    fun reset() {
        lastWritten = Double.NaN
    }

    companion object {
        const val DEFAULT_TOLERANCE = 0.0015
    }
}
