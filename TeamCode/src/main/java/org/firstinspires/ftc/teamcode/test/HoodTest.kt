package org.firstinspires.ftc.teamcode.test

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.hardware.ServoImplEx
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood

/*
 * Hood Test: checks the hood servo by itself, with nothing else on the robot moving.
 *
 * Nothing moves during INIT. After START the hood moves through 1.00 -> 0.46 -> 0.70 -> 0.46 on its own.
 * Then gamepad 1:
 *   dpad up / down ... hood +/- 0.02
 *   triangle ......... flip the flower servo (to check whether the flower arm blocks the hood)
 *
 * If the hood moves here but not in Qual Auto, something else in Qual Auto is in the way.
 * If it does not move here either, check the servo wire, the port in the Robot Configuration, and the hood gears.
 */
@Autonomous(name = "Hood Test", group = "BioBuzz Tuning")
class HoodTest : LinearOpMode() {
    override fun runOpMode() {
        val hood = Hood(hardwareMap)
        var flower: Flower? = null   // only created if you press triangle (creating it moves the flower)

        telemetry.addData("Hood servo", "port %d on %s", hood.servo.portNumber, hood.servo.connectionInfo)
        telemetry.addLine("Press START: the hood moves 1.00 -> 0.46 -> 0.70 -> 0.46.")
        telemetry.update()
        waitForStart()

        hood.setPosition(0.46)
        /*
        val sweep = listOf(1.0 to 1.0, 0.46 to 1.5, 0.70 to 1.5, 0.46 to 1.5)
        for ((position, seconds) in sweep) {
            val timer = ElapsedTime()
            while (opModeIsActive() && timer.seconds() < seconds) {
                hood.setPosition(position)
                show(hood, flower, "Sweep: going to %.2f".format(position))
            }
        }

         */

        var target = 0.46
        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) target += 0.02
            if (gamepad1.dpadDownWasPressed()) target -= 0.02
            target = target.coerceIn(minOf(Hood.START_POSITION, Hood.END_POSITION), maxOf(Hood.START_POSITION, Hood.END_POSITION))
            if (gamepad1.triangleWasPressed()) {
                val f = flower ?: Flower(hardwareMap).also { flower = it }
                f.flip()
            }
            hood.setPosition(target)
            show(hood, flower, "Manual: dpad up/down moves the hood, triangle flips the flower")
        }
    }

    private fun show(hood: Hood, flower: Flower?, status: String) {
        val pwm = (hood.servo as? ServoImplEx)?.isPwmEnabled
        telemetry.addLine(status)
        telemetry.addData("Hood sent", "%.2f (SDK reads back %.2f)", hood.position, hood.servo.position)
        telemetry.addData("Hood PWM", if (pwm == null) "unknown" else if (pwm) "ON" else "OFF")
        telemetry.addData("Hood servo", "port %d on %s", hood.servo.portNumber, hood.servo.connectionInfo)
        telemetry.addData("Flower", if (flower == null) "not touched" else "%.2f".format(flower.position))
        telemetry.update()
    }
}
