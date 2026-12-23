package org.firstinspires.ftc.teamcode.auto.Poses

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.auto.AutoAction
import org.firstinspires.ftc.teamcode.auto.AutoStep
import org.firstinspires.ftc.teamcode.game.Field

object StandardPose : AutoPose {
    /** False = point the turret straight forward (0 deg); true = auto-aim at the HIVE using odometry. */
    override val useAutoAim: Boolean = false

    /** Where the robot starts on the field (RED coordinates). */
    override val startPose: Pose = Field.pose(60.0, 7.8, 90.0)
    //first shoot
    val firstPose: Pose = Field.pose(60.0, 9.0, 90.0)

    // forward
    val secondPoseForward: Pose = Field.pose(60.0, 20.0, 90.0)
    // turn
    val secondPoseTurn: Pose = Field.pose(60.0, 20.0, 180.0)
    // move back and touch the wall
    val thirdPose: Pose = Field.pose(60.0, 7.8, 180.0)
    // move fast to just before the corner balls
    val fourthPose: Pose = Field.pose(25.0, 7.8, 180.0)
    // slow move into the corner to intake
    val fifthPose: Pose = Field.pose(0.0, 7.8, 180.0)
    // move back to the shooting position
    val sixthPose: Pose = Field.pose(60.0, 9.0, 90.0)

    // go back to the pos to be ready to park
    val seventhPose: Pose = Field.pose(20.0, 9.0, 90.0)
    // go to parking location
    val eighthPose: Pose = Field.pose(20.0, 95.0, 90.0)
    //go to the corner
    val ninthPose: Pose = Field.pose(10.0, 95.0, 90.0)

    /** Hood position commanded as soon as autonomous initializes. */
    override val initHoodPosition: Double = 0.44

    private val shootAction = AutoAction.SHOOT(
        rpm = 1950.0,
        hood = initHoodPosition,
        balls = 4,
        spinUpSeconds = 2.0,
    )

    /** Ordered list of steps QualAuto drives through and runs. */
    override val steps: List<AutoStep> = listOf(
        // 1. Move slightly off the wall and shoot the 4 preloaded POLLEN.
        AutoStep(pose = firstPose, action = shootAction),
        // 2. Pull forward off the wall before turning.
        AutoStep(pose = secondPoseForward),
        // 3. Turn to 180 deg with wall clearance.
        AutoStep(pose = secondPoseTurn),
        // 4. Move back to touch/align along the wall.
        AutoStep(pose = thirdPose),
        // 5. Drive fast along the wall to just before the corner balls with intake spinning up.
        AutoStep(pose = fourthPose, intakeWhileDriving = true),
        // 6. Drive slowly into the corner to intake the balls, then briefly hold intake to finish pulling them in.
        AutoStep(pose = fifthPose, action = AutoAction.INTAKE(seconds = 0.75), slow = true, intakeWhileDriving = true),
        // 7. Return to clearance off the wall at 180 deg before turning back to 90 deg.
        AutoStep(pose = secondPoseTurn),
        // 8. Turn back to 90 deg with wall clearance.
        AutoStep(pose = secondPoseForward),
        // 9. Move into the shooting pose and shoot the intaked POLLEN.
        AutoStep(pose = sixthPose, action = shootAction),
        // 10. Strafe to line up for parking.
        AutoStep(pose = seventhPose),
        // 11. Drive to the parking location.
        AutoStep(pose = eighthPose),
        // 11. Gently touch the wall in the corner.
        AutoStep(pose = ninthPose, slow = true),
    )

}