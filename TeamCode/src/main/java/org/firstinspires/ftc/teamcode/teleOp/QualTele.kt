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
import org.firstinspires.ftc.teamcode.game.PoseStorage
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.LoopTimer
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

    private val pacedFeeder = PacedFeeder()
    private val loopTimer = LoopTimer(RobotConstants.TELEOP_TELEMETRY_INTERVAL_SECONDS)

    private var manualAim = false
    private var forceCornerStart = false
    private var intakeOn = false
    private var manualRpm = DEFAULT_MANUAL_RPM
    private var manualHood = LOCKED_HOOD_POSITION ?: Hood.START_POSITION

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
        if (gamepad1.optionsWasPressed() || gamepad2.optionsWasPressed()) {
            forceCornerStart = !forceCornerStart
        }

        LOCKED_HOOD_POSITION?.let { shooter.hood.setPosition(it) }

        val handoff = if (forceCornerStart) null else PoseStorage.restore(blackboard)
        val poseSource = if (handoff != null) {
            "AUTO HANDOFF (x %.1f, y %.1f, h %.0f) — press OPTIONS to force corner".format(
                handoff.pose.x(), handoff.pose.y(), Math.toDegrees(handoff.pose.heading())
            )
        } else {
            "CORNER RESET (LEFT corner, left side on alliance wall)"
        }

        val hoodNote = LOCKED_HOOD_POSITION?.let { " | hood locked %.2f".format(it) } ?: ""
        val model = shooter.shotModel
        val modelLabel = if (model != null) {
            val scope = if (LOCKED_HOOD_POSITION != null) ", RPM only" else ""
            "MLP (${model.configTag}, ${model.mlp.inputSize}-in$scope)$hoodNote"
        } else {
            "SHOT TABLE (auto distance RPM)$hoodNote"
        }

        telemetry.addData("Alliance", alliance)
        telemetry.addData("Pose Source", poseSource)
        telemetry.addData("Shot Source", modelLabel)
        telemetry.addData("Paced Feeder", if (RobotConstants.USE_PACED_FEEDER_IN_TELEOP) "ON (g2 RT = direct dump)" else "OFF")
        telemetry.addData("Hood", "target %.2f | servo %.2f".format(shooter.hood.position, shooter.hood.servo.position))
        telemetry.update()
    }

    override fun start() {
        val now = System.nanoTime()
        loopTimer.reset(now)
        pacedFeeder.reset()

        val handoff = if (forceCornerStart) null else PoseStorage.restore(blackboard)
        if (handoff != null) {
            follower.setPose(handoff.pose)
            handoff.upCell?.let { hive.upCell = it }
        } else {
            follower.setPose(relocalizePose)
        }
        flower.goToInit()
    }

    override fun loop() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }

        val now = System.nanoTime()
        val dt = loopTimer.tick(now)

        follower.update()
        val pose = follower.pose()
        val velocity = follower.velocity()
        PoseStorage.save(pose, hive.upCell, blackboard)

        drive(pose)
        controls(dt)

        // In AUTO-AIM mode, use MLP (if loaded) OR ShotTable for distance-based RPM.
        // Manual RPM / hood are only forced when manualAim is toggled ON.
        if (!manualAim) {
            shooter.rpmOverride = null
            // TODO: Revert once we get better shot data — set LOCKED_HOOD_POSITION to null so ShotTable/MLP controls hood too.
            shooter.hoodOverride = LOCKED_HOOD_POSITION
        } else {
            shooter.rpmOverride = manualRpm
            shooter.hoodOverride = LOCKED_HOOD_POSITION ?: manualHood
        }

        // Freeze target RPM & hood prediction while actively shooting so battery sag does not shift them mid-burst.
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

        if (loopTimer.shouldUpdateTelemetry(now)) {
            showTelemetry(pose)
        }
    }

    override fun stop() {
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
                manualRpm = (shooter.setting.flywheelRpm + shooter.rpmOffset).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
                manualHood = shooter.hood.position
                shooter.turretTrimDegrees = shooter.turret.angleDegrees
                gamepad2.rumbleBlips(2)
            } else {
                shooter.turretTrimDegrees = 0.0
                gamepad2.rumble(250)
            }
        }

        // Gamepad 1 dpad up / down: adjust flywheel RPM (+/- 50), as trim in AUTO mode or direct in MANUAL mode.
        var rpmDelta = 0.0
        if (gamepad1.dpadUpWasPressed()) {
            rpmDelta += 50.0
        }
        if (gamepad1.dpadDownWasPressed()) {
            rpmDelta -= 50.0
        }
        if (rpmDelta != 0.0) {
            if (!manualAim) {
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
            if (!manualAim) {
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
        val directDump = gamepad2.right_trigger_pressed && !outtake
        val usePaced = RobotConstants.USE_PACED_FEEDER_IN_TELEOP && !directDump
        val pacedShooting = pacedFeeder.update(usePaced && shoot, shooter, intake, transfer)

        if (outtake) {
            intakeOn = false
            intake.eject()
            transfer.reverse()
        } else if (pacedShooting) {
            // PacedFeeder drives intake & transfer one ball at a time with recovery gating.
        } else if (shoot || directDump) {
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
            manualAim -> "MANUAL"
            shooter.usingShotModel -> "MLP"
            else -> "TABLE"
        }
        val feederTag = if (pacedFeeder.state != PacedFeeder.State.IDLE) " | ${pacedFeeder.state}" else ""
        val wantedRpm = (shooter.rpmOverride ?: (shooter.setting.flywheelRpm + shooter.rpmOffset))
            .coerceIn(0.0, RobotConstants.SET_MAX_RPM)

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
            "%.0f / %.0f rpm [%s, v=%.2f] | hood %.2f".format(
                shooter.flywheel.currentRpm(),
                wantedRpm,
                shooter.flywheel.mode,
                shooter.flywheel.voltageScale,
                shooter.hood.position
            )
        )
        if (shooter.flywheel.usingBackupEncoder || shooter.flywheel.secondMotorFault) {
            telemetry.addData(
                "FLYWHEEL FAULT",
                "backupEnc=%s | motor2FightCutoff=%s".format(
                    shooter.flywheel.usingBackupEncoder,
                    shooter.flywheel.secondMotorFault
                )
            )
        }
        telemetry.addData(
            "Pose",
            "x %.1f  y %.1f  h %.0f | %.1f V | %.1f ms (%.0f Hz)".format(
                pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                shooter.battery.volts, loopTimer.loopMs, loopTimer.loopHz
            )
        )
        telemetry.update()
    }

    companion object {
        private const val TURRET_MANUAL_TURN_DPS = 60.0
        private const val DEFAULT_MANUAL_RPM = 2000.0

        // TODO: Revert once we get better shot data — set to null to re-enable ShotTable/MLP & manual hood control in TeleOp.
        private val LOCKED_HOOD_POSITION: Double? = 0.44
    }
}

@TeleOp(name = "Qual TeleOp Red", group = "BioBuzz")
class QualTeleRed : QualTele(Alliance.RED)

@TeleOp(name = "Qual TeleOp Blue", group = "BioBuzz")
class QualTeleBlue : QualTele(Alliance.BLUE)
