package org.firstinspires.ftc.teamcode.teleOp

import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.game.ShotFeatures
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import kotlin.math.PI
import kotlin.math.abs

/*
 * Simple TeleOp: no cameras. The turret aims at our up HIVE CELL using odometry (the Pinpoint).
 * Pick "Simple TeleOp Red" or "Simple TeleOp Blue" (bottom of this file).
 *
 * DRIVER (gamepad 1)
 *   left stick ........ drive (field-centric: push away from you = robot goes away from you)
 *   right stick X ..... turn
 *   right bumper ...... hold for slow mode
 *   left bumper ....... hold to turn the robot so the turret has the most room (if the shooter says
 *                       TURN THE ROBOT). With forward at servo 0.1, the CELL ends up behind the robot, to its right.
 *   right trigger ..... intake
 *   OPTIONS + dpad down  robot is in the start corner (see below): reset position there
 *   OPTIONS + SHARE ... robot is facing straight away from you: reset heading only
 *   dpad up / down .... flywheel RPM +/- 100
 *
 * SHOOTING (gamepad 1 OR gamepad 2, both work)
 *   triangle .......... flywheel on / off
 *   cross ............. hold to shoot (feeds immediately in both AUTO and MANUAL aim)
 *   dpad left / right . the up CELL is the one on your left / right (press this every time the HIVE tips)
 *   square ............ AUTO aim <-> MANUAL aim (turret straight ahead).
 *                       Use MANUAL if odometry is lost and you cannot reset it.
 *   left trigger ...... un-jam (intake + transfer backwards)
 * GAMEPAD 2 only
 *   dpad up / down .... hood position +/- 0.1
 *   bumpers ........... nudge the aim left / right
 *
 * Before START: put the robot in the start corner, back on your alliance wall: the corner at the BOTTOM of
 * the field map (RED: on your RIGHT, BLUE: on your LEFT). See Field.cornerPose().
 * Auto aim works from anywhere on the field: it does NOT check which side of the HIVE you are on. Only shoot
 * when you can see the up CELL's opening facing you (a shot at the back of a CELL: rule G417).
 * Auto aim is only as good as odometry and the turret calibration (Shooter Tuner, step 2).
 */
abstract class SimpleTele(private val alliance: Alliance) : OpMode() {
    private lateinit var hubs: List<LynxModule>
    private lateinit var follower: Follower
    private lateinit var intake: Intake
    private lateinit var transfer: Transfer
    private lateinit var shooter: Shooter
    private lateinit var hive: HiveTracker

    // Never use "runtime" for matchtime: it starts counting at INIT, not at START.
    private val matchTimer = ElapsedTime()
    private val loopTimer = ElapsedTime()
    private var loopMs = 0.0
    private var flywheelStoppedAtEnd = false

    private var manualAim = false
    private var manualRpm = 1200.0
    private var manualHood = Hood.START_POSITION
    private var driverDpadDown = false   // gamepad 1 dpad down was pressed this loop (see drive())

    // RED drivers look toward +x, BLUE drivers look the other way (180 degrees).
    private val driverHeading = if (alliance == Alliance.RED) 0.0 else PI

    // RED drivers have the far-side CELL on their left, BLUE drivers have the audience-side CELL on their left.
    private val cellOnLeft = if (alliance == Alliance.RED) HiveCell.FAR_SIDE else HiveCell.AUDIENCE_SIDE

    override fun init() {
        // Read all the motor encoders at once, one time per loop, so the loop (and the aim) runs faster.
        // MANUAL means we throw away the old readings ourselves, at the start of loop(). (AUTO would read
        // the hub again every time the flywheel speed is read a second time in the same loop.)
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }

        follower = Constants.create(hardwareMap)
        intake = Intake(hardwareMap)
        transfer = Transfer(hardwareMap)
        shooter = Shooter(hardwareMap)
        hive = HiveTracker(alliance)

        // The position is set in start(): the Pinpoint is still calibrating right now.
        // Nothing moves during INIT (rule G403), so we do not touch the servos or motors here.
    }

    override fun init_loop() {
        telemetry.addData("Alliance", alliance)
        telemetry.addLine("Start position: put the robot in the corner on your ${Field.cornerSide(alliance)},")
        telemetry.addLine("back on your alliance wall, before pressing START.")
        telemetry.addData("Will aim at", "${cellName(hive.upCell)} CELL (if the HIVE tipped, press dpad after START)")
        telemetry.addLine("Press START only when TELEOP begins: the turret moves right away (rule G403).")
        telemetry.update()
    }

    override fun start() {
        matchTimer.reset()
        loopTimer.reset()
        follower.setPose(Field.cornerPose(alliance))
    }

    override fun loop() {
        // Throw away last loop's motor readings (MANUAL bulk caching, see init()).
        for (hub in hubs) {
            hub.clearBulkCache()
        }
        loopMs = loopTimer.milliseconds()
        loopTimer.reset()
        follower.update()
        val pose = follower.pose()
        val velocity = follower.velocity()   // on the field: vx, vy in inches per second, omega in radians per second

        drive(pose)
        shooterButtons()

        // TELEOP is over: stop the flywheel once (rule G404). Then press STOP on the Driver Station.
        if (!flywheelStoppedAtEnd && matchTimer.seconds() > RobotConstants.TELEOP_SECONDS) {
            shooter.isOn = false
            flywheelStoppedAtEnd = true
        }

        // Use the manually set RPM and hood in both AUTO and MANUAL aim.
        shooter.rpmOverride = manualRpm
        shooter.hoodOverride = manualHood

        // AUTO: point the turret at the up CELL's opening. MANUAL: point the turret straight ahead.
        if (manualAim) {
            shooter.aimStraight(RobotConstants.MANUAL_DISTANCE_INCHES)
        } else {
            // Aim from where the robot will be by the time the turret gets there, so it keeps up while moving.
            val aimFrom = poseAhead(pose, velocity, RobotConstants.TURRET_LOOKAHEAD_SECONDS)
            shooter.aimAt(aimFrom, aimPoint(aimFrom, velocity))
        }
        intakeAndShoot()

        showTelemetry(pose)
    }

    override fun stop() {
        shooter.isOn = false
        shooter.flywheel.setRpm(0.0)
        intake.stop()
        transfer.stop()
        follower.stop()
        follower.update()   // the follower only sends commands to the motors in update()
    }

    /** Where the robot will be in this many seconds if it keeps moving and turning the way it is now. */
    private fun poseAhead(pose: Pose, velocity: Velocity, seconds: Double): Pose {
        return Pose(
            pose.x() + velocity.vx * seconds,
            pose.y() + velocity.vy * seconds,
            pose.heading() + velocity.omega * seconds,
        )
    }

    /** The up CELL's opening. When shooting on the move is turned on, a "lead" point next to it. */
    private fun aimPoint(pose: Pose, velocity: Velocity): Pose {
        val target = hive.target()
        if (!RobotConstants.USE_LEAD_IN_TELEOP) return target
        return ShotFeatures.leadPoint(target, pose, velocity, RobotConstants.BALL_FLIGHT_SECONDS)
    }

    private fun drive(pose: Pose) {
        val forward = -gamepad1.left_stick_y.toDouble()
        val strafe = -gamepad1.left_stick_x.toDouble()
        var turn = -gamepad1.right_stick_x.toDouble()

        if (gamepad1.left_bumper) {
            // Turn the robot so the target CELL is in the middle of the turret's range, where the turret has
            // the most room both ways: the CELL ends up turret.middleDegrees from the robot's front (servo 0.5).
            // Positive turn = counterclockwise (left). You still drive with the left stick.
            val middle = Math.toRadians(shooter.turret.middleDegrees)
            val wantedHeading = Field.headingTo(pose, hive.target()) - middle
            val headingError = Angle.normalizeSigned(wantedHeading - pose.heading())
            turn = (headingError * RobotConstants.AIM_TURN_GAIN).coerceIn(-1.0, 1.0)
        }

        var speed = 1.0
        if (gamepad1.right_bumper) {
            speed = RobotConstants.SLOW_MODE_SPEED
        }

        // Field-centric: turn the stick direction so it is measured from the drivers, not from the robot.
        val powers = ManualDrive.fieldCentric(
            forward * speed, strafe * speed, turn * speed, pose.heading(), driverHeading
        )
        follower.manual(powers)   // sent to the motors at the next follower.update()

        // Fix odometry drift using a spot you can find by feel. Two buttons, so it cannot happen by accident.
        // Read the dpad press only here (reading it uses it up); without OPTIONS it means "shorter".
        driverDpadDown = gamepad1.dpadDownWasPressed()
        if (driverDpadDown && gamepad1.options) {
            follower.setPose(Field.cornerPose(alliance))
            gamepad1.rumble(300)
        }
        if (gamepad1.shareWasPressed() && gamepad1.options) {
            follower.setPose(pose.withHeading(driverHeading))
            gamepad1.rumble(300)
        }
    }

    private fun shooterButtons() {
        if (gamepad1.triangleWasPressed() || gamepad2.triangleWasPressed()) {
            shooter.isOn = !shooter.isOn
        }
        if (gamepad1.squareWasPressed() || gamepad2.squareWasPressed()) {
            manualAim = !manualAim
        }

        // Pick the up CELL by hand: the one on your left or right.
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) {
            hive.upCell = cellOnLeft
        }
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) {
            hive.upCell = cellOnLeft.other()
        }

        // Gamepad 1 dpad up / down: manually set flywheel RPM (+/- 100).
        // (OPTIONS + dpad down is the corner position reset instead.)
        if (gamepad1.dpadUpWasPressed() && !gamepad1.options) {
            manualRpm = (manualRpm + 100.0).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
        }
        if (driverDpadDown && !gamepad1.options) {
            manualRpm = (manualRpm - 100.0).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
        }

        // Gamepad 2 dpad up / down: manually set hood position (+/- 0.1).
        if (gamepad2.dpadUpWasPressed()) {
            manualHood = (manualHood + 0.1).coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
        }
        if (gamepad2.dpadDownWasPressed()) {
            manualHood = (manualHood - 0.1).coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
        }

        // Nudge the aim (positive = more to the left).
        if (gamepad2.leftBumperWasPressed()) {
            shooter.turretTrimDegrees += 1.0
        }
        if (gamepad2.rightBumperWasPressed()) {
            shooter.turretTrimDegrees -= 1.0
        }
    }

    /** One chain of if / else if, so each motor gets exactly one command per loop. */
    private fun intakeAndShoot() {
        val unJam = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed
        val wantsToShoot = gamepad1.cross || gamepad2.cross

        if (unJam) {
            intake.eject()
            transfer.reverse()
        } else if (wantsToShoot) {
            intake.intake()
            transfer.feed()
        } else if (gamepad1.right_trigger_pressed) {
            intake.intake()
            transfer.reverse()
        } else {
            intake.stop()
            transfer.stop()
        }
    }

    /** Which CELL, in words the drivers use. */
    private fun cellName(cell: HiveCell): String {
        if (cell == cellOnLeft) return "LEFT"
        return "RIGHT"
    }

    private fun showTelemetry(pose: Pose) {
        // Most important first.
        val shooterStatus = when {
            !shooter.isOn -> "FLYWHEEL OFF"
            !manualAim && shooter.targetOutOfReach() -> "TURN THE ROBOT: the turret cannot reach"
            else -> "ON"
        }
        telemetry.addData("Shooter", shooterStatus)
        telemetry.addData("Target", "${cellName(hive.upCell)} CELL")
        // Where odometry says the CELL is, seen from the robot. Check it by eye: if this is wrong, the problem is
        // odometry (or where the robot started), not the turret.
        val cellDegrees = Math.toDegrees(Angle.normalizeSigned(Field.headingTo(pose, hive.target()) - pose.heading()))
        telemetry.addData(
            "CELL is",
            "%.0f deg to the %s of the robot's front, %.0f in away".format(
                abs(cellDegrees), if (cellDegrees >= 0) "LEFT" else "RIGHT", Field.distance(pose, hive.target())
            )
        )
        telemetry.addData(
            "Aim",
            "%s  distance %.0f in, turret %.0f deg (wants %.0f, trim %+.0f)".format(
                if (manualAim) "MANUAL" else "AUTO",
                shooter.distance,
                shooter.turret.angleDegrees, shooter.wantedTurretAngle, shooter.turretTrimDegrees
            )
        )
        telemetry.addData(
            "Flywheel",
            "%.0f / %.0f rpm (%s), hood %.2f".format(
                shooter.flywheel.currentRpm(), manualRpm, if (shooter.isOn) "ON" else "OFF", manualHood
            )
        )
        telemetry.addData(
            "Position",
            "x %.1f  y %.1f  heading %.0f".format(pose.x(), pose.y(), Math.toDegrees(pose.heading()))
        )
        telemetry.addData("Turret servo", "%.3f".format(shooter.turret.servoPosition))
        telemetry.addData("Loop", "%.0f ms".format(loopMs))
        val secondsLeft = (RobotConstants.TELEOP_SECONDS - matchTimer.seconds()).coerceAtLeast(0.0)
        if (secondsLeft > 0.0) {
            telemetry.addData("Time left", "%d:%02d".format(secondsLeft.toInt() / 60, secondsLeft.toInt() % 60))
        } else {
            telemetry.addLine("TELEOP is over: press STOP on the Driver Station.")
        }
        telemetry.update()
    }
}

@TeleOp(name = "Simple TeleOp Red", group = "BioBuzz")
class SimpleTeleRed : SimpleTele(Alliance.RED)

@TeleOp(name = "Simple TeleOp Blue", group = "BioBuzz")
class SimpleTeleBlue : SimpleTele(Alliance.BLUE)
