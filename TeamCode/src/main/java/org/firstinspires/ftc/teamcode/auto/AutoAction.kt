package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.tools.Hood

/** Action to run once the robot arrives at an [AutoStep] pose. */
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
