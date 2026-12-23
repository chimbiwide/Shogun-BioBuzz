package org.firstinspires.ftc.teamcode.auto.Poses

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.auto.AutoStep
import org.firstinspires.ftc.teamcode.game.Field

object ThreeTipPose: AutoPose {
    override val startPose: Pose = Field.pose(60.0, 7.8, 90.0)
    //first shoot
    val firstPose: Pose = Field.pose(60.0, 9.0, 90.0)
    // forward
    val secondPoseForward: Pose = Field.pose(60.0, 20.0, 90.0)
    // turn
    val secondPoseTurn: Pose = Field.pose(60.0, 20.0, 180.0)
    // move back and touch the wall
    val thirdPose: Pose = Field.pose(60.0, 8.5, 180.0)
    // move fast to just before the corner balls
    val fourthPose: Pose = Field.pose(25.0, 8.5, 180.0)
    // slow move into the corner to intake
    val fifthPose: Pose = Field.pose(0.0, 8.5, 180.0)
    // move back to the shooting position
    val sixthPose: Pose = Field.pose(60.0, 9.0, 90.0)
    // go to shoting in the far position
    val seventhPose: Pose = Field.pose(65.0, 138.0, 90.0)
    // go in front of flower
    val eighthPose: Pose = Field.pose(65.0, 120.0, -90.0)
    // move forward
    val ninthPose: Pose = Field.pose(55.0, 120.0, 90.0)
    // intake at flower
    val tenthPose: Pose = Field.pose(46.0,132.0, 90.0)
    // go back
    val eleventhPose: Pose = Field.pose(50.0, 120.0, 90.0)
    // go back to shooting
    val twelfthPose: Pose = Field.pose(65.0, 138.0, -90.0)


    override val steps: List<AutoStep> = listOf(
        AutoStep(pose = firstPose),
        AutoStep(pose = secondPoseForward),
        AutoStep(pose = secondPoseTurn),
        AutoStep(pose = thirdPose),
        AutoStep(pose = fourthPose),
        AutoStep(pose = fifthPose, slow = true),
        AutoStep(pose = sixthPose),
        AutoStep(pose = seventhPose),
        AutoStep(pose = eighthPose, slow = true),
        AutoStep(pose = ninthPose),
        AutoStep(pose= tenthPose, slow = true),
        AutoStep(pose = eleventhPose),
        AutoStep(pose = twelfthPose),
    )
}