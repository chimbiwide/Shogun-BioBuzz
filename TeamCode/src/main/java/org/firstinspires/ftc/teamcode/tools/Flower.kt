package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConstants

/**
 * The flower stick servo: flips between FLOWER_END_POSITION and FLOWER_INIT_POSITION.
 * Initializes at FLOWER_END_POSITION.
 */
class Flower(hardwareMap: HardwareMap) {
    val servo: Servo = hardwareMap.get(Servo::class.java, RobotConstants.FLOWER_SERVO)

    private var atEnd = true

    var position = RobotConstants.FLOWER_END_POSITION
        private set

    init {
        servo.position = position
    }

    /** Flips between FLOWER_INIT_POSITION and FLOWER_END_POSITION. */
    fun flip() {
        atEnd = !atEnd
        position = if (atEnd) RobotConstants.FLOWER_END_POSITION else RobotConstants.FLOWER_INIT_POSITION
        servo.position = position
    }
}
