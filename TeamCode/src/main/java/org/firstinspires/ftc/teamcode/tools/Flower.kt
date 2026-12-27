package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConstants

/**
 * The flower stick servo: flips between FLOWER_INIT_POSITION and FLOWER_END_POSITION.
 * Initializes at FLOWER_INIT_POSITION.
 */
class Flower(hardwareMap: HardwareMap) {
    val servo: Servo = hardwareMap.get(Servo::class.java, RobotConstants.FLOWER_SERVO)
    private val servoCache = ServoPositionCache(RobotConstants.SERVO_WRITE_CACHE_DELTA)

    private var atEnd = false

    var position = RobotConstants.FLOWER_INIT_POSITION
        private set

    init {
        servoCache.write(servo, position)
    }

    /** Moves the flower servo to FLOWER_INIT_POSITION. */
    fun goToInit() {
        atEnd = false
        position = RobotConstants.FLOWER_INIT_POSITION
        servoCache.write(servo, position)
    }

    /** Flips between FLOWER_INIT_POSITION and FLOWER_END_POSITION. */
    fun flip() {
        atEnd = !atEnd
        position = if (atEnd) RobotConstants.FLOWER_END_POSITION else RobotConstants.FLOWER_INIT_POSITION
        servoCache.write(servo, position)
    }
}
