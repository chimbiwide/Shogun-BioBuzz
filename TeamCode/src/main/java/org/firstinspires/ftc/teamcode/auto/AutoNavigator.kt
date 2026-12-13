package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.api.Paths
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Handles point-to-point Pedro path following and pose arrival checks during autonomous.
 */
class AutoNavigator(private val robot: AutoRobot) {

    /**
     * Drives the robot to [target] (in field coordinates for the active alliance),
     * optionally at slow speed and/or with the intake running.
     *
     * When [precise] is false (transition waypoints with no action), uses a slightly looser
     * heading tolerance so the robot moves straight to the next pose without waiting to micro-settle.
     */
    fun driveTo(
        target: Pose,
        slow: Boolean = false,
        intakeWhileDriving: Boolean = false,
        precise: Boolean = true,
    ) {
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

        val timeoutSeconds = if (slow) {
            RobotConstants.AUTO_SLOW_PATH_TIMEOUT_SECONDS
        } else {
            RobotConstants.AUTO_PATH_TIMEOUT_SECONDS
        }
        val timer = ElapsedTime()
        var stalledSince: Double? = null
        var arrived = false

        while (robot.isActive() && timer.seconds() < timeoutSeconds) {
            robot.update()
            if (isCloseTo(target, precise)) {
                arrived = true
                break
            }

            // If a wall or friction stops the robot, exit cleanly instead of waiting out the timeout.
            val elapsed = timer.seconds()
            val velocity = robot.follower.velocity()
            val almostStopped = hypot(velocity.vx, velocity.vy) < STALL_SPEED_INCHES_PER_SEC &&
                Math.toDegrees(abs(velocity.omega)) < STALL_TURN_DEGREES_PER_SEC
            if (elapsed >= STALL_MIN_DRIVE_SECONDS && almostStopped) {
                val since = stalledSince
                if (since == null) {
                    stalledSince = elapsed
                } else if (elapsed - since >= STALL_SETTLE_SECONDS) {
                    break
                }
            } else {
                stalledSince = null
            }
        }

        if (precise && arrived) {
            robot.follower.hold(target)
        } else if (robot.follower.isBusy()) {
            robot.follower.hold(robot.pose())
        }
        if (intakeWhileDriving) {
            robot.intake.stop()
            robot.transfer.stop()
        }
    }

    /** True when the robot is within position and heading tolerances of [target]. */
    fun isCloseTo(target: Pose, precise: Boolean = true): Boolean {
        val pose = robot.pose()
        val headingError = Math.toDegrees(abs(Angle.normalizeSigned(target.heading() - pose.heading())))
        val headingTolerance = if (precise) PRECISE_HEADING_TOLERANCE_DEGREES else WAYPOINT_HEADING_TOLERANCE_DEGREES
        return Field.distance(pose, target) < POSITION_TOLERANCE_INCHES && headingError < headingTolerance
    }

    companion object {
        private const val POSITION_TOLERANCE_INCHES = 1.5
        private const val PRECISE_HEADING_TOLERANCE_DEGREES = 3.5
        private const val WAYPOINT_HEADING_TOLERANCE_DEGREES = 6.0

        private const val STALL_MIN_DRIVE_SECONDS = 0.6
        private const val STALL_SPEED_INCHES_PER_SEC = 1.5
        private const val STALL_TURN_DEGREES_PER_SEC = 5.0
        private const val STALL_SETTLE_SECONDS = 0.35
    }
}
