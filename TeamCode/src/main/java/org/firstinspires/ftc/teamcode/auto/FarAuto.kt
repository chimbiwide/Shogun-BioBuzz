package org.firstinspires.ftc.teamcode.auto

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.auto.Poses.FarPose
import org.firstinspires.ftc.teamcode.game.Alliance

/**
 * Far autonomous: waits, shoots preloaded POLLEN, then drives across and backs into park.
 * Drives through [FarPose.steps] in order (written for RED; BLUE flips automatically).
 */
@Autonomous(name = "Far Auto Red", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Red")
class FarAutoRed : QualAuto(Alliance.RED, FarPose)

@Autonomous(name = "Far Auto Blue", group = "BioBuzz", preselectTeleOp = "Qual TeleOp Blue")
class FarAutoBlue : QualAuto(Alliance.BLUE, FarPose)
