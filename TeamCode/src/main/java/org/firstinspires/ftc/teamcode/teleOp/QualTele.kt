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
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.game.HiveTracker
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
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

    private var manualAim = false
    private var intakeOn = false
    private var manualRpm = DEFAULT_MANUAL_RPM
    private var manualHood = LOCKED_HOOD_POSITION ?: Hood.START_POSITION
    private var lastLoopNanos = 0L

    private val driverHeading = if (alliance == Alliance.RED) 0.0 else PI
    private val cellOnLeft = if (alliance == Alliance.RED) HiveCell.FAR_SIDE else HiveCell.AUDIENCE_SIDE
    // Same LEFT corner as Field.cornerPose, turned 90 deg left (left side on alliance wall, front on side wall).
    private val relocalizePose = Field.forAlliance(
        Field.pose(
            RobotConstants.CENTER_TO_SIDE_INCHES,
            Field.SIZE - RobotConstants.CENTER_TO_FRONT_INCHES,
            90.0
        ),
        alliance
    ).let { Pose(it.x(), it.y(), Angle.normalizeSigned(it.heading())) }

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

        LOCKED_HOOD_POSITION?.let {
            shooter.hoodOverride = it
            shooter.hood.setPosition(it)
        }
    }

    override fun init_loop() {
        LOCKED_HOOD_POSITION?.let { shooter.hood.setPosition(it) }

        val hoodNote = LOCKED_HOOD_POSITION?.let { " | hood locked %.2f".format(it) } ?: ""
        val model = shooter.shotModel
        val modelLabel = if (!RobotConstants.USE_SHOT_MODEL) {
            "DISABLED (manual %.0f RPM$hoodNote)".format(manualRpm)
        } else if (model != null) {
            val scope = if (LOCKED_HOOD_POSITION != null) ", RPM only" else ""
            "MLP (${model.configTag}, ${model.mlp.inputSize}-in$scope)$hoodNote"
        } else {
            "NONE (manual RPM/hood)$hoodNote"
        }
        telemetry.addData("Alliance", alliance)
        telemetry.addData("Shot Model", modelLabel)
        telemetry.addData("Hood", "target %.2f | servo %.2f".format(shooter.hood.position, shooter.hood.servo.position))
        telemetry.addLine("Bot should be in your LEFT corner, left side on your alliance wall, front on the side wall, facing your LEFT")
        telemetry.update()
    }

    override fun start() {
        lastLoopNanos = System.nanoTime()
        follower.setPose(relocalizePose)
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

        drive(pose)
        controls(dt)

        val useModel = !manualAim && shooter.hasShotModel
        if (useModel) {
            shooter.rpmOverride = null
            // TODO: Revert once we get better shot data — set LOCKED_HOOD_POSITION to null so MLP controls hood too.
            shooter.hoodOverride = LOCKED_HOOD_POSITION
        } else {
            shooter.rpmOverride = manualRpm
            shooter.hoodOverride = LOCKED_HOOD_POSITION ?: manualHood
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

    private fun drive(pose: Pose) {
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
        follower.manual(powers)
    }

    private fun controls(dt: Double) {
        // Gamepad 1 & 2 square: toggle flywheel on / off.
        if (gamepad1.squareWasPressed() or gamepad2.squareWasPressed()) {
            shooter.isOn = !shooter.isOn
        }

        // Gamepad 1 circle: toggle intake on / off.
        if (gamepad1.circleWasPressed()) {
            intakeOn = !intakeOn
        }

        // Gamepad 1 & 2 triangle: flip flower servo.
        if (gamepad1.triangleWasPressed() or gamepad2.triangleWasPressed()) {
            flower.flip()
        }

        // Gamepad 2 options: reset robot position to the start corner.
        if (gamepad2.optionsWasPressed()) {
            follower.setPose(relocalizePose)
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

        // Gamepad 1 dpad up / down: adjust flywheel RPM (+/- 50), as trim in MLP mode or direct in manual mode.
        val useModel = !manualAim && shooter.hasShotModel
        var rpmDelta = 0.0
        if (gamepad1.dpadUpWasPressed()) {
            rpmDelta += 50.0
        }
        if (gamepad1.dpadDownWasPressed()) {
            rpmDelta -= 50.0
        }
        if (rpmDelta != 0.0) {
            if (useModel) {
                val baseRpm = shooter.setting.flywheelRpm
                val nextRpm = (baseRpm + shooter.rpmOffset + rpmDelta).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
                shooter.rpmOffset = nextRpm - baseRpm
            } else {
                manualRpm = (manualRpm + rpmDelta).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
            }
        }

        // Gamepad 2 dpad left / right: aim for LEFT / RIGHT hive CELL.
        if (gamepad2.dpadLeftWasPressed()) {
            hive.upCell = cellOnLeft
        }
        if (gamepad2.dpadRightWasPressed()) {
            hive.upCell = cellOnLeft.other()
        }

        // Gamepad 2 dpad up / down: adjust hood angle (+/- 0.05), disabled while LOCKED_HOOD_POSITION is set.
        var hoodDelta = 0.0
        if (gamepad2.dpadUpWasPressed()) {
            hoodDelta += 0.05
        }
        if (gamepad2.dpadDownWasPressed()) {
            hoodDelta -= 0.05
        }
        if (LOCKED_HOOD_POSITION == null && hoodDelta != 0.0) {
            if (useModel) {
                val baseHood = shooter.setting.hoodPosition
                val nextHood = (baseHood + shooter.hoodOffset + hoodDelta)
                    .coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
                shooter.hoodOffset = nextHood - baseHood
            } else {
                manualHood = (manualHood + hoodDelta)
                    .coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
            }
        }

        // Gamepad 2 bumpers (hold): smoothly turn turret left / right.
        val turretTurn = (if (gamepad2.left_bumper) 1.0 else 0.0) - (if (gamepad2.right_bumper) 1.0 else 0.0)
        if (turretTurn != 0.0) {
            shooter.turretTrimDegrees += turretTurn * TURRET_MANUAL_TURN_DPS * dt
            shooter.turretTrimDegrees = if (manualAim) {
                shooter.turretTrimDegrees.coerceIn(shooter.turret.minDegrees, shooter.turret.maxDegrees)
            } else {
                shooter.turretTrimDegrees.coerceIn(-180.0, 180.0)
            }
        }
    }

    private fun intakeAndShoot() {
        val outtake = gamepad1.left_trigger_pressed
        val shoot = (gamepad1.cross || gamepad2.cross) && !outtake

        if (outtake) {
            intakeOn = false
            intake.eject()
            transfer.reverse()
        } else if (shoot) {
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
        val wantedRpm = (shooter.rpmOverride ?: (shooter.setting.flywheelRpm + shooter.rpmOffset))
            .coerceIn(0.0, RobotConstants.SET_MAX_RPM)

        telemetry.addData("Shooter", "$shooterStatus [$shotSource]")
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
        private const val DEFAULT_MANUAL_RPM = 2000.0

        // TODO: Revert once we get better shot data — set to null to re-enable MLP & manual hood control in TeleOp.
        private val LOCKED_HOOD_POSITION: Double? = 0.44
    }
}

@TeleOp(name = "Qual TeleOp Red", group = "BioBuzz")
class QualTeleRed : QualTele(Alliance.RED)

@TeleOp(name = "Qual TeleOp Blue", group = "BioBuzz")
class QualTeleBlue : QualTele(Alliance.BLUE)
