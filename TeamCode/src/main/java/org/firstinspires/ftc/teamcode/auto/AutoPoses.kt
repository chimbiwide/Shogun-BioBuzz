package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.tools.Hood

/** Action to run once the robot arrives at an AutoStep pose. */
sealed class AutoAction {
    object NONE : AutoAction()

    /**
     * Spin up and feed POLLEN.
     * Pass rpm / hood to override ShotTable, or leave null to use ShotTable for the distance.
     */
    data class SHOOT(
        val rpm: Double? = 1500.0,
        val hood: Double? = Hood.START_POSITION,
        val spinUpSeconds: Double = 1.0,
        val feedSeconds: Double = RobotConstants.FEED_SECONDS,
    ) : AutoAction()

    /** Hold position and run intake for this many seconds. */
    data class INTAKE(val seconds: Double = RobotConstants.AUTO_GARDEN_INTAKE_SECONDS) : AutoAction()

    /** Flip the flower servo once. */
    object FLIP_FLOWER : AutoAction()

    /** Hold position for this many seconds. */
    data class WAIT(val seconds: Double) : AutoAction()
}

/**
 * One waypoint in autonomous.
 * Leave pose = null to stay in place and just run the action without driving.
 * Poses are written for RED; BLUE automatically flips them via Field.forAlliance().
 */
data class AutoStep(
    val pose: Pose? = null,
    val action: AutoAction = AutoAction.NONE,
    val slow: Boolean = false,
    val intakeWhileDriving: Boolean = false,
)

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
        AutoStep(pose= firstPose, action = AutoAction.SHOOT(rpm = 2000.0, hood = 0.46, spinUpSeconds = 2.0, feedSeconds = 2.0 )),
    )
}
