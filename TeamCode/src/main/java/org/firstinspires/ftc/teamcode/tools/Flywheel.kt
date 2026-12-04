package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import kotlin.math.abs

/**
 * The flywheel: two motors on one shaft. Both motors always get the same power.
 *
 *   setPower(0.6) ...... both motors get 0.6 power, right now. No speed control.
 *   setRpm(3000.0) ..... ONE step of our speed control (PIDF on motor1's encoder). Call it EVERY loop
 *                        while you want that speed: it only changes the power when you call it.
 *   currentRpm() ....... how fast it really spins (motor1's encoder)
 *   motor1, motor2 ..... the SDK motors themselves
 */
class Flywheel(
    hardwareMap: HardwareMap,
    flywheel1: String = RobotConstants.FLYWHEEL_MOTOR_1,
    flywheel2: String = RobotConstants.FLYWHEEL_MOTOR_2,
    direction: DcMotorSimple.Direction =
        if (RobotConstants.FLYWHEEL_REVERSED) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
) {
    val motor1: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, flywheel1)
    val motor2: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, flywheel2)

    /** The power we last sent to both motors (-1 to 1). */
    var power = 0.0
        private set

    /** The speed setRpm() is holding, in RPM. 0 after setPower() or stop(). */
    var targetRpm = 0.0
        private set

    // The speed control's memory. Shown here so you can print it.
    var errorRpm = 0.0          // target - current, at the last setRpm()
        private set
    private var integral = 0.0
    private var lastError = 0.0
    private val stepTimer = ElapsedTime()

    init {
        motor1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        motor2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT

        motor1.direction = direction
        motor2.direction = direction

        // We set the power ourselves. The encoder still measures the speed in this mode.
        motor1.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor2.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }

    /** Both motors get this power (-1 to 1) now. Turns the speed control off. */
    fun setPower(newPower: Double) {
        targetRpm = 0.0
        errorRpm = 0.0
        integral = 0.0
        lastError = 0.0
        send(newPower)
    }

    /**
     * One step of the speed control, toward this many RPM. 0 (or less) = setPower(0.0): the flywheel coasts.
     *   power = P * error + I * (sum of error * seconds) + D * (change in error per second) + F * target
     * with speeds in ticks per second (the gains in RobotConstants are for ticks per second).
     */
    fun setRpm(rpm: Double) {
        if (rpm <= 0.0) {
            setPower(0.0)
            return
        }
        targetRpm = rpm

        // Time since the last step: one loop. On the first step (or after a long pause) use a normal loop time.
        var dt = stepTimer.seconds()
        stepTimer.reset()
        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02
        }

        val target = rpmToTicksPerSecond(rpm)
        val error = target - motor1.velocity
        integral += error * dt
        val newPower = RobotConstants.FLYWHEEL_P * error +
            RobotConstants.FLYWHEEL_I * integral +
            RobotConstants.FLYWHEEL_D * (error - lastError) / dt +
            RobotConstants.FLYWHEEL_F * target
        lastError = error
        errorRpm = ticksPerSecondToRpm(error)

        send(newPower)
    }

    /** How fast the flywheel is really spinning, in RPM (motor1's encoder). */
    fun currentRpm(): Double {
        return ticksPerSecondToRpm(motor1.velocity)
    }

    /** True when setRpm() is running and the speed is within FLYWHEEL_RPM_TOLERANCE of it. */
    fun isAtSpeed(): Boolean {
        if (targetRpm <= 0.0) return false
        return abs(currentRpm() - targetRpm) < RobotConstants.FLYWHEEL_RPM_TOLERANCE
    }

    fun stop() {
        setPower(0.0)
    }

    private fun send(newPower: Double) {
        power = newPower.coerceIn(-1.0, 1.0)
        motor1.power = power
        motor2.power = power
    }

    /** The SDK measures speed in encoder ticks per second: RPM * ticks per turn / 60 seconds. */
    private fun rpmToTicksPerSecond(rpm: Double): Double {
        return rpm * RobotConstants.FLYWHEEL_TICKS_PER_REV / 60.0
    }

    private fun ticksPerSecondToRpm(ticksPerSecond: Double): Double {
        return ticksPerSecond * 60.0 / RobotConstants.FLYWHEEL_TICKS_PER_REV
    }
}
