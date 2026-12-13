package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.tools.Hood

/** Action to run once the robot arrives at an [AutoStep] pose. */
sealed class AutoAction {
    object NONE : AutoAction()

    /**
     * Spin up and shoot [balls] POLLEN one at a time, waiting for the flywheel to recover between shots.
     * Pass rpm / hood to override ShotTable, or leave null to use ShotTable for the distance.
     */
    data class SHOOT(
        val rpm: Double? = 1500.0,
        val hood: Double? = Hood.START_POSITION,
        val balls: Int = RobotConstants.AUTO_SHOOT_BALLS,
        val spinUpSeconds: Double = RobotConstants.SPIN_UP_TIMEOUT_SECONDS,
        val feedTimeoutSeconds: Double = RobotConstants.AUTO_SHOT_FEED_TIMEOUT_SECONDS,
        val minRecoverySeconds: Double = RobotConstants.AUTO_SHOT_MIN_RECOVERY_SECONDS,
        val recoveryTimeoutSeconds: Double = RobotConstants.AUTO_SHOT_RECOVERY_TIMEOUT_SECONDS,
        val reversePulseSeconds: Double = RobotConstants.AUTO_SHOT_REVERSE_PULSE_SECONDS,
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
