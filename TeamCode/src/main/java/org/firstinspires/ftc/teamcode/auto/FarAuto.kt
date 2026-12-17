package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.game.Alliance

/**
 * Far autonomous: waits, shoots preloaded POLLEN, then drives across and backs into park.
 * Drives through AutoPoses.farSteps in order (written for RED; BLUE flips automatically).
 */
abstract class FarAuto(alliance: Alliance) : QualAuto(alliance) {
    override val startPose: Pose
        get() = AutoPoses.farStartPose

    override fun steps(): List<AutoStep> = AutoPoses.farSteps
}

@Autonomous(name = "Far Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
class FarAutoRed : FarAuto(Alliance.RED)

@Autonomous(name = "Far Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
class FarAutoBlue : FarAuto(Alliance.BLUE)
