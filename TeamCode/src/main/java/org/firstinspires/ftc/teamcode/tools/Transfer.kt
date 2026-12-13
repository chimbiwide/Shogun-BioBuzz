package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.control.motor

class Transfer(
    hardwareMap: HardwareMap,
    name: String = RobotConstants.TRANSFER_MOTOR,
    direction: DcMotorSimple.Direction = DcMotorSimple.Direction.REVERSE
) : motor(hardwareMap, name, direction) {

    init {
        motor.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
    }

    fun feed(power: Double = RobotConstants.TRANSFER_FEED_POWER) {
        run(power)
    }

    fun reverse(power: Double = RobotConstants.TRANSFER_REVERSE_POWER) {
        run(power)
    }

    fun whileIntaking() {
        run(RobotConstants.TRANSFER_POWER_WHILE_INTAKING)
    }
}
