package org.firstinspires.ftc.teamcode.auto

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.auto.Poses.ThreeTipPose
import org.firstinspires.ftc.teamcode.game.Alliance


@Autonomous(name = "Three Tip Red", group = "BioBuzz")
class ThreeTipAutoRed : QualAuto(Alliance.RED, ThreeTipPose)