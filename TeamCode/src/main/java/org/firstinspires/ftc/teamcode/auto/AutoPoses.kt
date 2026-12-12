package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.game.Field

/**
 * Customizable autonomous route (written for RED; BLUE flips automatically).
 *
 * Edit startPose and the steps list below — QualAuto iterates over steps in order.
 * You can paste poses straight from the Auto Planner TeleOp (/sdcard/FIRST/data/auto_plans/).
 */
object AutoPoses {
    /** False = point the turret straight forward (0 deg); true = auto-aim at the HIVE using odometry. */
    const val useAutoAim: Boolean = false

    /** Where the robot starts on the field (RED coordinates). */
    val startPose: Pose = Field.pose(60.0, 7.8, 90.0)
    val firstPose: Pose = Field.pose(60.0, 9.0, 90.0)

    /** Ordered list of steps QualAuto drives through and runs. */
    val steps: List<AutoStep> = listOf(
        AutoStep(pose = firstPose, action = AutoAction.SHOOT(rpm = 2000.0, hood = 0.46, spinUpSeconds = 2.0, feedSeconds = 2.0)),
    )
}
