package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.api.Paths
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.abs

/**
 * Handles point-to-point Pedro path following and pose arrival checks during autonomous.
 */
class AutoNavigator(private val robot: AutoRobot) {

    /**
     * Drives the robot to [target] (in field coordinates for the active alliance),
     * optionally at slow speed and/or with the intake running.
     */
    fun driveTo(target: Pose, slow: Boolean = false, intakeWhileDriving: Boolean = false) {
        val here = robot.pose()
        val holding = Field.distance(here, target) < POSITION_TOLERANCE_INCHES
        if (holding) {
            robot.follower.hold(target)
        } else {
            // Pedro 3.0.0: use .constant() on Paths.line (do not use .linear()).
            var path = Paths.line(here, target).constant(target.heading())
            if (slow) {
                path = path.with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.AUTO_SLOW_SPEED))
            }
            robot.follower.follow(path)
        }

        if (intakeWhileDriving) {
            robot.intake.intake()
            robot.transfer.reverse()
        }

        val timer = ElapsedTime()
        while (robot.isActive() && timer.seconds() < RobotConstants.AUTO_PATH_TIMEOUT_SECONDS) {
            robot.update()
            if ((holding || !robot.follower.isBusy()) && isCloseTo(target)) break
        }
        if (robot.follower.isBusy()) {
            robot.follower.hold(robot.pose())
        }
        if (intakeWhileDriving) {
            robot.intake.stop()
            robot.transfer.stop()
        }
    }

    /** True when the robot is within position and heading tolerances of [target]. */
    fun isCloseTo(target: Pose): Boolean {
        val pose = robot.pose()
        val headingError = Math.toDegrees(abs(Angle.normalizeSigned(target.heading() - pose.heading())))
        return Field.distance(pose, target) < POSITION_TOLERANCE_INCHES && headingError < HEADING_TOLERANCE_DEGREES
    }

    companion object {
        private const val POSITION_TOLERANCE_INCHES = 2.0
        private const val HEADING_TOLERANCE_DEGREES = 3.0
    }
}
