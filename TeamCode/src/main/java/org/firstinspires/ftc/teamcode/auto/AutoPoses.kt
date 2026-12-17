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

    // far auto, at the opposite side of the hive
    val farStartPose: Pose = Field.pose(60.0, 7.8, 90.0)
    // wait for 5 seconds
    val waitTime: Double = 15.0
    // move forward and shoot
    val farFirstPose: Pose = Field.pose(60.0, 9.0, 90.0)
    // move forward more
    val farSecondPose: Pose = Field.pose(60.0, 17.5, 90.0)
    // go to be prepared to turn around
    val farThirdPose: Pose = Field.pose(105.7, 17.5, 0.0)
    // turn
    val farFourthPose: Pose = Field.pose(102.7, 17.5, -90.0)
    // go back into park
    val farEndPose: Pose = Field.pose(102.7, 26.7, -90.0)




    /** Hood position commanded as soon as autonomous initializes. */
    const val INIT_HOOD_POSITION: Double = 0.44

    private val shootAction = AutoAction.SHOOT(
        rpm = 1950.0,
        hood = INIT_HOOD_POSITION,
        balls = 4,
        spinUpSeconds = 2.0,
    )

    /** Ordered list of steps QualAuto drives through and runs. */
    val steps: List<AutoStep> = listOf(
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

    /** Ordered list of steps FarAuto drives through and runs. */
    val farSteps: List<AutoStep> = listOf(
        // 1. Wait at the start pose before shooting.
        AutoStep(action = AutoAction.WAIT(waitTime)),
        // 2. Move slightly off the wall and shoot the 4 preloaded POLLEN.
        AutoStep(pose = farFirstPose, action = shootAction),
        // 3. Move straight forward off the wall to clear the flower.
        AutoStep(pose = farSecondPose),
        // 4. Drive across and turn to 0 deg to line up before turning around.
        AutoStep(pose = farThirdPose),
        // 5. Turn to -90 deg to face away from the park zone.
        AutoStep(pose = farFourthPose),
        // 6. Back slowly into the park zone.
        AutoStep(pose = farEndPose, slow = true),
    )
}
