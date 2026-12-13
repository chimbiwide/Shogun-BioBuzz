package org.firstinspires.ftc.teamcode.teleOp

import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.control.DriveSlewLimiter
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.PacedFeeder
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import kotlin.math.PI

abstract class QualTele(private val alliance: Alliance) : OpMode() {
    private lateinit var hubs: List<LynxModule>
    private lateinit var follower: Follower
    private lateinit var intake: Intake
    private lateinit var transfer: Transfer
    private lateinit var shooter: Shooter
    private lateinit var flower: Flower
    private lateinit var hive: HiveTracker

    private val driveLimiter = DriveSlewLimiter()
    private val pacedFeeder = PacedFeeder()

    private var manualAim = false
    private var intakeOn = false
    private var manualRpm = 1500.0
    private var manualHood = Hood.START_POSITION
    private var lastLoopNanos = 0L

    private val driverHeading = if (alliance == Alliance.RED) 0.0 else PI
    private val cellOnLeft = if (alliance == Alliance.RED) HiveCell.FAR_SIDE else HiveCell.AUDIENCE_SIDE

    override fun init() {
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }

        follower = Constants.create(hardwareMap)
        intake = Intake(hardwareMap)
        transfer = Transfer(hardwareMap)
        shooter = Shooter(hardwareMap)
        flower = Flower(hardwareMap)
        hive = HiveTracker(alliance)
    }

    override fun init_loop() {
        val modelLabel = shooter.shotModel?.let { "MLP (${it.configTag}, ${it.mlp.inputSize}-in)" } ?: "NONE (manual RPM/hood)"
        telemetry.addData("Alliance", alliance)
        telemetry.addData("Shot Model", modelLabel)
        telemetry.addLine("Bot should be in your LEFT corner, back on your alliance wall, facing the other alliance wall")
        telemetry.update()
    }

    override fun start() {
        lastLoopNanos = System.nanoTime()
        driveLimiter.reset()
        pacedFeeder.reset()
        follower.setPose(Field.cornerPose(alliance))
        flower.goToInit()
    }

    override fun loop() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }

        val now = System.nanoTime()
        val dt = ((now - lastLoopNanos) / 1e9).coerceIn(0.0, 0.1)
        lastLoopNanos = now

        follower.update()
        val pose = follower.pose()
        val velocity = follower.velocity()

        drive(pose, dt)
        controls(dt)

        val useModel = !manualAim && shooter.hasShotModel
        if (useModel) {
            shooter.rpmOverride = null
            shooter.hoodOverride = null
        } else {
            shooter.rpmOverride = manualRpm
            shooter.hoodOverride = manualHood
        }

        // Freeze MLP RPM & hood prediction while actively shooting so battery sag does not shift them mid-burst.
        val outtake = gamepad1.left_trigger_pressed
        val shootHeld = (gamepad1.cross || gamepad2.cross) && !outtake
        shooter.lockSetting = shootHeld && shooter.isOn

        if (manualAim) {
            shooter.aimStraight(RobotConstants.MANUAL_DISTANCE_INCHES)
        } else {
            val aimFrom = poseAhead(pose, velocity, RobotConstants.TURRET_LOOKAHEAD_SECONDS)
            shooter.aimAt(aimFrom, hive.target(), hive.upCell)
        }

        intakeAndShoot()
        showTelemetry(pose)
    }

    override fun stop() {
        driveLimiter.reset()
        pacedFeeder.reset()
        shooter.isOn = false
        shooter.flywheel.setRpm(0.0)
        intake.stop()
        transfer.stop()
        follower.stop()
        follower.update()
    }

    private fun poseAhead(pose: Pose, velocity: Velocity, seconds: Double): Pose {
        return Pose(
            pose.x() + velocity.vx * seconds,
            pose.y() + velocity.vy * seconds,
            pose.heading() + velocity.omega * seconds,
        )
    }

    private fun drive(pose: Pose, dt: Double) {
        val forward = -gamepad1.left_stick_y.toDouble()
        val strafe = -gamepad1.left_stick_x.toDouble()
        var turn = -gamepad1.right_stick_x.toDouble()

        if (gamepad1.left_bumper) {
            val middle = Math.toRadians(shooter.turret.middleDegrees)
            val wantedHeading = Field.headingTo(pose, hive.target()) - middle
            val headingError = Angle.normalizeSigned(wantedHeading - pose.heading())
            turn = (headingError * RobotConstants.AIM_TURN_GAIN).coerceIn(-1.0, 1.0)
        }

        val speed = if (gamepad1.right_bumper) RobotConstants.SLOW_MODE_SPEED else 1.0
        val powers = ManualDrive.fieldCentric(
            forward * speed, strafe * speed, turn * speed, pose.heading(), driverHeading
        )
        follower.manual(driveLimiter.limit(powers, dt))
    }

    private fun controls(dt: Double) {
        // Gamepad 1 & 2 square: toggle flywheel on / off.
        if (gamepad1.squareWasPressed() || gamepad2.squareWasPressed()) {
            shooter.isOn = !shooter.isOn
        }

        // Gamepad 1 circle: toggle intake on / off.
        if (gamepad1.circleWasPressed()) {
            intakeOn = !intakeOn
        }

        // Gamepad 1 dpad up / down: adjust flywheel RPM (+/- 50), as trim in MLP mode or direct in manual mode.
        val useModel = !manualAim && shooter.hasShotModel
        if (gamepad1.dpadUpWasPressed()) {
            if (useModel) {
                shooter.rpmOffset += 50.0
            } else {
                manualRpm = (manualRpm + 50.0).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
            }
        }
        if (gamepad1.dpadDownWasPressed()) {
            if (useModel) {
                shooter.rpmOffset -= 50.0
            } else {
                manualRpm = (manualRpm - 50.0).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
            }
        }

        // Gamepad 1 & 2 triangle: flip flower servo.
        if (gamepad1.triangleWasPressed() || gamepad2.triangleWasPressed()) {
            flower.flip()
        }

        // Gamepad 2 options: reset robot position to the start corner.
        if (gamepad2.optionsWasPressed()) {
            follower.setPose(Field.cornerPose(alliance))
            gamepad2.rumble(300)
        }

        // Gamepad 2 circle: toggle between AUTO and MANUAL aim (rumbles to confirm).
        if (gamepad2.circleWasPressed()) {
            manualAim = !manualAim
            if (manualAim) {
                if (shooter.hasShotModel) {
                    manualRpm = (shooter.setting.flywheelRpm + shooter.rpmOffset).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
                    manualHood = shooter.hood.position
                }
                shooter.turretTrimDegrees = shooter.turret.angleDegrees
                gamepad2.rumbleBlips(2)
            } else {
                shooter.turretTrimDegrees = 0.0
                gamepad2.rumble(250)
            }
        }

        // Gamepad 2 dpad left / right: aim for LEFT / RIGHT hive CELL.
        if (gamepad2.dpadLeftWasPressed()) {
            hive.upCell = cellOnLeft
        }
        if (gamepad2.dpadRightWasPressed()) {
            hive.upCell = cellOnLeft.other()
        }

        // Gamepad 2 dpad up / down: adjust hood angle (+/- 0.05), as trim in MLP mode or direct in manual mode.
        if (gamepad2.dpadUpWasPressed()) {
            if (useModel) {
                shooter.hoodOffset += 0.05
            } else {
                manualHood = (manualHood + 0.05).coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
            }
        }
        if (gamepad2.dpadDownWasPressed()) {
            if (useModel) {
                shooter.hoodOffset -= 0.05
            } else {
                manualHood = (manualHood - 0.05).coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
            }
        }

        // Gamepad 2 bumpers (hold): smoothly turn turret left / right.
        val turretTurn = (if (gamepad2.left_bumper) 1.0 else 0.0) - (if (gamepad2.right_bumper) 1.0 else 0.0)
        if (turretTurn != 0.0) {
            shooter.turretTrimDegrees += turretTurn * TURRET_MANUAL_TURN_DPS * dt
            if (manualAim) {
                shooter.turretTrimDegrees = shooter.turretTrimDegrees.coerceIn(
                    shooter.turret.minDegrees, shooter.turret.maxDegrees
                )
            }
        }
    }

    private fun intakeAndShoot() {
        val outtake = gamepad1.left_trigger_pressed
        val shoot = (gamepad1.cross || gamepad2.cross) && !outtake
        val pacedShooting = pacedFeeder.update(shoot, shooter, intake, transfer)

        if (outtake) {
            intakeOn = false
            intake.eject()
            transfer.reverse()
        } else if (pacedShooting) {
            // One-ball-at-a-time shooting handled by pacedFeeder (reverse pulse + flywheel recovery).
        } else if (shoot) {
            // Flywheel is off: still allow direct feed when cross is held.
            intake.intake()
            transfer.feed()
        } else if (intakeOn) {
            intake.intake()
            transfer.reverse()
        } else {
            intake.stop()
            transfer.stop()
        }
    }

    private fun showTelemetry(pose: Pose) {
        val shooterStatus = when {
            !shooter.isOn -> "FLYWHEEL OFF"
            !manualAim && shooter.targetOutOfReach() -> "TURN THE ROBOT"
            else -> "ON"
        }
        val cellSide = if (hive.upCell == cellOnLeft) "LEFT" else "RIGHT"

        val shotSource = when {
            manualAim || !shooter.hasShotModel -> "MANUAL"
            shooter.usingShotModel -> "MLP"
            else -> "TABLE"
        }
        val wantedRpm = shooter.rpmOverride ?: (shooter.setting.flywheelRpm + shooter.rpmOffset)

        val feederTag = if (pacedFeeder.state != PacedFeeder.State.IDLE) " | ${pacedFeeder.state}" else ""
        telemetry.addData("Shooter", "$shooterStatus [$shotSource]$feederTag")
        telemetry.addData("Intake", if (intakeOn) "ON" else "OFF")
        telemetry.addData("Flower", "%.2f".format(flower.position))
        telemetry.addData("Target", "$cellSide CELL")
        telemetry.addData(
            "Aim",
            "%s | %.0f in (%.0f deg) | turret %.0f deg (trim %+.0f)".format(
                if (manualAim) "MANUAL" else "AUTO",
                shooter.distance,
                shooter.offAxisDegrees,
                shooter.turret.angleDegrees,
                shooter.turretTrimDegrees
            )
        )
        telemetry.addData(
            "Flywheel",
            "%.0f / %.0f rpm (%s) | hood %.2f".format(
                shooter.flywheel.currentRpm(),
                wantedRpm,
                if (shooter.isOn) "ON" else "OFF",
                shooter.hood.position
            )
        )
        telemetry.addData(
            "Pose",
            "x %.1f  y %.1f  h %.0f | battery %.1f V".format(
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), shooter.battery.volts
            )
        )
        telemetry.update()
    }

    companion object {
        private const val TURRET_MANUAL_TURN_DPS = 60.0
    }
}

@TeleOp(name = "Qual TeleOp Red", group = "BioBuzz")
class QualTeleRed : QualTele(Alliance.RED)

@TeleOp(name = "Qual TeleOp Blue", group = "BioBuzz")
class QualTeleBlue : QualTele(Alliance.BLUE)
