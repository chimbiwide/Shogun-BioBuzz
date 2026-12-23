package org.firstinspires.ftc.teamcode.auto.Poses

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.auto.AutoAction
import org.firstinspires.ftc.teamcode.auto.AutoStep
import org.firstinspires.ftc.teamcode.game.Field

object FarPose : AutoPose {
    /** False = point the turret straight forward (0 deg); true = auto-aim at the HIVE using odometry. */
    override val useAutoAim: Boolean = false

    /** Where the robot starts on the field (RED coordinates). */
    override val startPose: Pose = Field.pose(60.0, 7.8, 90.0)
    // wait before shooting
    val waitTime: Double = 15.0
    // move forward and shoot
    val firstPose: Pose = Field.pose(60.0, 9.0, 90.0)
    // move forward more
    val secondPose: Pose = Field.pose(60.0, 17.5, 90.0)
    // go to be prepared to turn around
    val thirdPose: Pose = Field.pose(105.7, 17.5, 0.0)
    // turn
    val fourthPose: Pose = Field.pose(102.7, 17.5, -90.0)
    // go back into park
    val endPose: Pose = Field.pose(102.7, 26.7, -90.0)

    /** Hood position commanded as soon as autonomous initializes. */
    override val initHoodPosition: Double = 0.44

    private val shootAction = AutoAction.SHOOT(
        rpm = 1950.0,
        hood = initHoodPosition,
        balls = 4,
        spinUpSeconds = 2.0,
    )

    /** Ordered list of steps FarAuto drives through and runs. */
    override val steps: List<AutoStep> = listOf(
        // 1. Wait at the start pose before shooting.
        AutoStep(action = AutoAction.WAIT(waitTime)),
        // 2. Move slightly off the wall and shoot the 4 preloaded POLLEN.
        AutoStep(pose = firstPose, action = shootAction),
        // 3. Move straight forward off the wall to clear the flower.
        AutoStep(pose = secondPose),
        // 4. Drive across and turn to 0 deg to line up before turning around.
        AutoStep(pose = thirdPose),
        // 5. Turn to -90 deg to face away from the park zone.
        AutoStep(pose = fourthPose),
        // 6. Back slowly into the park zone.
        AutoStep(pose = endPose, slow = true),
    )
}
