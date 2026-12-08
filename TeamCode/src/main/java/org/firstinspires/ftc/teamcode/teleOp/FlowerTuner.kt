package org.firstinspires.ftc.teamcode.teleOp

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.RobotConstants

/*
 * Flower Tuner: find FLOWER_INIT_POSITION and FLOWER_END_POSITION for RobotConstants.kt.
 *
 * GAMEPAD 1
 *   dpad up / down ........ move flower servo +/- 0.01 (hold right bumper for +/- 0.05)
 *   cross ................. record current position as INIT pos (for testing)
 *   circle ................ record current position as END pos (for testing)
 *   triangle .............. flip between recorded INIT and END positions to test
 */
@TeleOp(name = "Flower Tuner", group = "BioBuzz Tuning")
class FlowerTuner : OpMode() {
    private lateinit var flowerServo: Servo

    private var position = 0.5
    private var savedInit = RobotConstants.FLOWER_INIT_POSITION
    private var savedEnd = RobotConstants.FLOWER_END_POSITION
    private var atEnd = true

    override fun init() {
        flowerServo = hardwareMap.get(Servo::class.java, RobotConstants.FLOWER_SERVO)
    }

    override fun init_loop() {
        telemetry.addLine("Flower Tuner ready. Press START to move the servo.")
        telemetry.addLine("dpad up/down: +/- 0.01 (hold RB for +/- 0.05)")
        telemetry.update()
    }

    override fun start() {
        flowerServo.position = position
    }

    override fun loop() {
        val step = if (gamepad1.right_bumper) 0.05 else 0.01

        if (gamepad1.dpadUpWasPressed()) {
            position = (position + step).coerceIn(0.0, 1.0)
        }
        if (gamepad1.dpadDownWasPressed()) {
            position = (position - step).coerceIn(0.0, 1.0)
        }

        if (gamepad1.crossWasPressed()) {
            savedInit = position
        }
        if (gamepad1.circleWasPressed()) {
            savedEnd = position
        }
        if (gamepad1.triangleWasPressed()) {
            atEnd = !atEnd
            position = if (atEnd) savedEnd else savedInit
        }

        flowerServo.position = position

        telemetry.addData("Flower pos", "%.3f".format(position))
        telemetry.addData("Step", "%.2f (hold RB for 0.05)".format(step))
        telemetry.addData("FLOWER_INIT_POSITION (cross)", "%.3f".format(savedInit))
        telemetry.addData("FLOWER_END_POSITION (circle)", "%.3f".format(savedEnd))
        telemetry.addLine("triangle: test flip between INIT and END")
        telemetry.update()
    }
}
