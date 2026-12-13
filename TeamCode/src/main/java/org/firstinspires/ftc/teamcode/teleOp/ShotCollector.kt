package org.firstinspires.ftc.teamcode.teleOp

import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import com.pedropathing.math.Pose
import com.pedropathing.math.Velocity
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.game.ShotFeatures
import org.firstinspires.ftc.teamcode.logging.CsvFile
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Battery
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.PacedFeeder
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import java.io.File
import kotlin.math.abs

/*
 * Simplified Shot Collector for stationary 4-ball groups (RED half of the field).
 * Controls match QualTele as closely as possible.
 *
 * Workflow:
 *   1. Drive to a spot and stop. If a trained MLP (model_weights.json) is loaded, RPM & hood
 *      start at the MLP prediction; refine them with g1 dpad up/down or g2 sticks, press g2 SHARE
 *      to reset trims back to the raw MLP prediction, or g1 triangle to toggle MLP / MANUAL.
 *   2. Hold cross (gamepad 1 OR gamepad 2) to shoot all 4 POLLEN one at a time (PacedFeeder).
 *      Snapshots distance, off-axis, battery, RPM and hood when ball 1 begins feeding.
 *   3. Press ONE score button on gamepad 2 for how many of the 4 went in (0..4):
 *        dpad down = 0/4   dpad left = 1/4   dpad up = 2/4   dpad right = 3/4   triangle = 4/4
 *      Press another score button before the next burst to fix a misclick, or circle to discard.
 *
 * Files are saved on the Control Hub in /sdcard/FIRST/data/shots/groups_Shot-Collector_*.csv
 */
@TeleOp(name = "Shot Collector", group = "BioBuzz Tuning")
class ShotCollector : OpMode() {
    private data class BurstSnapshot(
        val group: Int,
        val seconds: Double,
        val cell: String,
        val distanceInches: Double,
        val offAxisDegrees: Double,
        val x: Double,
        val y: Double,
        val headingDegrees: Double,
        val turretDegrees: Double,
        val turretTrimDegrees: Double,
        val targetRpm: Double,
        val launchRpm: Double,
        val hoodPosition: Double,
        val hoodDegrees: Double,
        val batteryVolts: Double,
    )

    private lateinit var hubs: List<LynxModule>
    private lateinit var follower: Follower
    private lateinit var intake: Intake
    private lateinit var transfer: Transfer
    private lateinit var shooter: Shooter
    private lateinit var battery: Battery
    private var csvFile: CsvFile? = null
    private var runName = "unknown"

    private val clock = ElapsedTime()
    private val rpmStick = StickSteps()
    private val pacedFeeder = PacedFeeder()
    private var lastLoopNanos = 0L

    // RED drivers look toward +x and have FAR_SIDE on their left, AUDIENCE_SIDE on their right.
    private val cellOnLeft = HiveCell.FAR_SIDE
    private var targetCell = HiveCell.AUDIENCE_SIDE

    private var intakeOn = false
    private var useMlp = true
    private var manualRpm = 1500.0
    private var manualHood = Hood.START_POSITION

    private var nextGroupNumber = 1
    private var rowsWritten = 0
    private var pendingBurst: BurstSnapshot? = null
    private var lastLoggedBurst: BurstSnapshot? = null
    private var lastStatus = "Shoot a 4-ball group, then press 0-4 on gamepad 2"

    override fun init() {
        if (RobotConstants.USE_PANELS) {
            telemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)
        }
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }

        follower = Constants.create(hardwareMap)
        intake = Intake(hardwareMap)
        transfer = Transfer(hardwareMap)
        shooter = Shooter(hardwareMap)
        battery = Battery(hardwareMap)
    }

    override fun init_loop() {
        val modelLabel = shooter.shotModel?.let { "MLP (${it.configTag}, ${it.mlp.inputSize}-in)" } ?: "NONE (manual RPM/hood)"
        telemetry.addData("Shot Model", modelLabel)
        telemetry.addLine("Put the robot in RED's LEFT corner (back on RED wall, left side on FAR wall), facing BLUE.")
        telemetry.addLine("Load 4 POLLEN. Shoot all 4, then log how many went in (0..4) on gamepad 2.")
        telemetry.update()
    }

    override fun start() {
        clock.reset()
        pacedFeeder.reset()
        lastLoopNanos = System.nanoTime()
        follower.setPose(Field.cornerPose(Alliance.RED))
        val file = CsvFile(File(AppUtil.ROBOT_DATA_DIR, "shots"), "groups_Shot-Collector", COLUMNS)
        csvFile = file
        runName = file.file?.nameWithoutExtension ?: "unknown"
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
        battery.update()

        drive(pose)
        controls(dt)

        // Stationary auto-aim straight at the CELL opening (no velocity lead).
        // Uses MLP prediction (+ operator trims) when loaded & enabled, otherwise manual RPM & hood.
        // Freeze MLP RPM & hood prediction while shooting so battery sag does not shift them mid-burst.
        val outtake = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed
        val shootHeld = (gamepad1.cross || gamepad2.cross) && !outtake
        shooter.lockSetting = shootHeld && shooter.isOn

        val useModel = useMlp && shooter.hasShotModel
        if (useModel) {
            shooter.rpmOverride = null
            shooter.hoodOverride = null
        } else {
            shooter.rpmOverride = manualRpm
            shooter.hoodOverride = manualHood
        }
        val target = Field.openingPosition(Alliance.RED, targetCell)
        shooter.aimAt(pose, target, targetCell, battery.volts)

        intakeAndShoot(pose, velocity, target)
        showTelemetry(pose, velocity, target)
    }

    override fun stop() {
        pacedFeeder.reset()
        shooter.isOn = false
        shooter.flywheel.setRpm(0.0)
        intake.stop()
        transfer.stop()
        follower.stop()
        follower.update()
        csvFile?.close()
    }

    private fun drive(pose: Pose) {
        val forward = -gamepad1.left_stick_y.toDouble()
        val strafe = -gamepad1.left_stick_x.toDouble()
        var turn = -gamepad1.right_stick_x.toDouble()

        if (gamepad1.left_bumper) {
            val middle = Math.toRadians(shooter.turret.middleDegrees)
            val wantedHeading = Field.headingTo(pose, Field.openingPosition(Alliance.RED, targetCell)) - middle
            val headingError = Angle.normalizeSigned(wantedHeading - pose.heading())
            turn = (headingError * RobotConstants.AIM_TURN_GAIN).coerceIn(-1.0, 1.0)
        }

        val speed = if (gamepad1.right_bumper) RobotConstants.SLOW_MODE_SPEED else 1.0
        follower.manual(ManualDrive.fieldCentric(forward * speed, strafe * speed, turn * speed, pose.heading(), 0.0))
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

        // Gamepad 1 dpad left / right: switch target CELL (LEFT / RIGHT from RED drivers' view).
        if (gamepad1.dpadLeftWasPressed()) {
            targetCell = cellOnLeft
        }
        if (gamepad1.dpadRightWasPressed()) {
            targetCell = cellOnLeft.other()
        }

        // Gamepad 1 triangle: toggle MLP prediction vs MANUAL RPM/hood (when a model is loaded).
        if (gamepad1.triangleWasPressed() && shooter.hasShotModel) {
            useMlp = !useMlp
            if (useMlp) {
                shooter.rpmOffset = 0.0
                shooter.hoodOffset = 0.0
                lastStatus = "Switched to MLP prediction (trims reset)"
                gamepad1.rumble(250)
            } else {
                manualRpm = activeTargetRpm()
                manualHood = activeTargetHood()
                lastStatus = "Switched to MANUAL RPM/hood"
                gamepad1.rumbleBlips(2)
            }
        }

        // Gamepad 2 share: reset RPM/hood trims back to raw MLP prediction (or snap manual values to it).
        if (gamepad2.shareWasPressed() && shooter.hasShotModel) {
            shooter.rpmOffset = 0.0
            shooter.hoodOffset = 0.0
            shooter.resetSettingDeadband()
            if (!useMlp) {
                manualRpm = shooter.setting.flywheelRpm.coerceIn(0.0, RobotConstants.SET_MAX_RPM)
                manualHood = shooter.setting.hoodPosition.coerceIn(
                    RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION
                )
            }
            lastStatus = "Snapped RPM & hood to MLP prediction"
            gamepad2.rumbleBlips(1)
        }

        val useModel = useMlp && shooter.hasShotModel

        // Flywheel RPM (+/- 50): gamepad 1 dpad up/down OR gamepad 2 left stick Y.
        var rpmDelta = 0.0
        if (gamepad1.dpadUpWasPressed()) {
            rpmDelta += RobotConstants.SET_RPM_STEP
        }
        if (gamepad1.dpadDownWasPressed()) {
            rpmDelta -= RobotConstants.SET_RPM_STEP
        }
        val rpmSteps = rpmStick.update(-gamepad2.left_stick_y.toDouble())
        if (rpmSteps != 0) {
            rpmDelta += rpmSteps * RobotConstants.SET_RPM_STEP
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

        // Gamepad 2 options: reset robot position to RED start corner.
        if (gamepad2.optionsWasPressed()) {
            follower.setPose(Field.cornerPose(Alliance.RED))
            gamepad2.rumble(300)
        }

        // Gamepad 2 right stick Y: smoothly adjust hood position (proportional to stick deflection).
        val hoodInput = gamepad2.right_stick_y.toDouble()
        if (abs(hoodInput) > HOOD_STICK_DEADBAND) {
            val hoodDelta = hoodInput * HOOD_MANUAL_SPEED * dt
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
        }

        // Gamepad 2 circle: discard pending burst (e.g., accidental dry-fire or jam).
        if (gamepad2.circleWasPressed() && pendingBurst != null) {
            pendingBurst = null
            lastStatus = "Pending group discarded (not saved)"
            gamepad2.rumbleBlips(2)
        }

        // Score the 4-ball group on gamepad 2: down=0, left=1, up=2, right=3, triangle=4.
        var madeOf4: Int? = null
        if (gamepad2.dpadDownWasPressed()) madeOf4 = 0
        if (gamepad2.dpadLeftWasPressed()) madeOf4 = 1
        if (gamepad2.dpadUpWasPressed()) madeOf4 = 2
        if (gamepad2.dpadRightWasPressed()) madeOf4 = 3
        if (gamepad2.triangleWasPressed()) madeOf4 = 4

        if (madeOf4 != null) {
            logScore(madeOf4)
        }
    }

    private fun intakeAndShoot(pose: Pose, velocity: Velocity, target: Pose) {
        val outtake = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed
        val shoot = (gamepad1.cross || gamepad2.cross) && !outtake
        val pacedShooting = pacedFeeder.update(shoot, shooter, intake, transfer)

        if (outtake) {
            intakeOn = false
            intake.eject()
            transfer.reverse()
        } else if (pacedShooting) {
            // Capture the group snapshot right when ball 1 begins feeding at settled target RPM.
            if (pacedFeeder.state == PacedFeeder.State.FEEDING) {
                lastLoggedBurst = null
                if (pendingBurst == null) {
                    pendingBurst = captureSnapshot(pose, velocity, target)
                }
            }
        } else if (shoot) {
            // Flywheel is off: still allow direct feed when cross is held.
            lastLoggedBurst = null
            if (pendingBurst == null) {
                pendingBurst = captureSnapshot(pose, velocity, target)
            }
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

    private fun activeTargetRpm(): Double {
        return (shooter.rpmOverride ?: (shooter.setting.flywheelRpm + shooter.rpmOffset))
            .coerceIn(0.0, RobotConstants.SET_MAX_RPM)
    }

    private fun activeTargetHood(): Double {
        return (shooter.hoodOverride ?: (shooter.setting.hoodPosition + shooter.hoodOffset))
            .coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
    }

    private fun captureSnapshot(pose: Pose, velocity: Velocity, target: Pose): BurstSnapshot {
        val features = ShotFeatures.compute(pose, velocity, target, targetCell)
        return BurstSnapshot(
            group = nextGroupNumber++,
            seconds = clock.seconds(),
            cell = targetCell.name,
            distanceInches = features.distanceInches,
            offAxisDegrees = features.offAxisDegrees,
            x = pose.x(),
            y = pose.y(),
            headingDegrees = Math.toDegrees(pose.heading()),
            turretDegrees = shooter.turret.angleDegrees,
            turretTrimDegrees = shooter.turretTrimDegrees,
            targetRpm = if (shooter.isOn) activeTargetRpm() else 0.0,
            launchRpm = shooter.flywheel.currentRpm(),
            hoodPosition = shooter.hood.position,
            hoodDegrees = shooter.hood.angleDegrees(),
            batteryVolts = battery.volts,
        )
    }

    private fun logScore(madeOf4: Int) {
        val burst = pendingBurst ?: lastLoggedBurst ?: return
        val isRelabel = (pendingBurst == null)

        val file = csvFile
        if (file != null && file.isWorking()) {
            file.addRow(
                listOf(
                    runName, RobotConstants.SHOOTER_CONFIG_TAG, burst.group, burst.seconds, burst.cell,
                    burst.distanceInches, burst.offAxisDegrees,
                    burst.x, burst.y, burst.headingDegrees,
                    burst.turretDegrees, burst.turretTrimDegrees,
                    burst.targetRpm, burst.launchRpm, burst.hoodPosition, burst.hoodDegrees,
                    burst.batteryVolts, madeOf4, madeOf4 / 4.0,
                )
            )
            file.flush()
            if (file.isWorking()) {
                rowsWritten += 1
            }
        }

        pendingBurst = null
        lastLoggedBurst = burst
        gamepad2.rumbleBlips(1)
        lastStatus = if (isRelabel) {
            "Group #%d updated to %d/4".format(burst.group, madeOf4)
        } else {
            "Group #%d saved: %d/4 (%.0f in, %.0f rpm, hood %.2f)".format(
                burst.group, madeOf4, burst.distanceInches, burst.launchRpm, burst.hoodPosition
            )
        }
    }

    private fun showTelemetry(pose: Pose, velocity: Velocity, target: Pose) {
        val features = ShotFeatures.compute(pose, velocity, target, targetCell)
        if (features.offAxisDegrees > 90.0) {
            val switchButton = if (targetCell == cellOnLeft) "dpad right" else "dpad left"
            telemetry.addLine(
                "!!! WRONG CELL? Behind opening (%.0f deg off-axis) - press g1 %s !!!".format(
                    features.offAxisDegrees, switchButton
                )
            )
        }

        val pending = pendingBurst
        if (pending != null) {
            telemetry.addLine(
                "SCORE GROUP #%d (%.0f in, %.0f rpm, hood %.2f): down=0 left=1 up=2 right=3 triangle=4 | circle=discard".format(
                    pending.group, pending.distanceInches, pending.launchRpm, pending.hoodPosition
                )
            )
        } else {
            telemetry.addData("Status", lastStatus)
        }

        val shooterStatus = when {
            !shooter.isOn -> "FLYWHEEL OFF"
            shooter.targetOutOfReach() -> "TURN THE ROBOT: the turret cannot reach"
            else -> "ON"
        }
        val useModel = useMlp && shooter.hasShotModel
        val shotSource = when {
            !useModel -> "MANUAL"
            shooter.usingShotModel -> "MLP"
            else -> "TABLE"
        }
        val feederTag = if (pacedFeeder.state != PacedFeeder.State.IDLE) " | ${pacedFeeder.state}" else ""
        telemetry.addData("Shooter", "$shooterStatus [$shotSource]$feederTag")
        telemetry.addData("Intake", if (intakeOn) "ON" else "OFF")
        telemetry.addData("Target CELL", "RED %s (%s)".format(targetCell, if (targetCell == cellOnLeft) "LEFT" else "RIGHT"))
        telemetry.addData(
            "Now",
            "distance %.1f in | off-axis %.0f deg | turret %.0f deg (trim %+.0f)".format(
                features.distanceInches, features.offAxisDegrees, shooter.turret.angleDegrees, shooter.turretTrimDegrees
            )
        )
        val wantedRpm = activeTargetRpm()
        if (useModel) {
            telemetry.addData(
                "Flywheel",
                "%.0f / %.0f rpm (base %.0f %+.0f) | hood %.2f (base %.2f %+.2f)".format(
                    shooter.flywheel.currentRpm(),
                    wantedRpm,
                    shooter.setting.flywheelRpm,
                    shooter.rpmOffset,
                    shooter.hood.position,
                    shooter.setting.hoodPosition,
                    shooter.hoodOffset
                )
            )
        } else {
            telemetry.addData(
                "Flywheel",
                "%.0f / %.0f rpm (%s) | hood %.2f".format(
                    shooter.flywheel.currentRpm(), wantedRpm, if (shooter.isOn) "ON" else "OFF", shooter.hood.position
                )
            )
        }
        telemetry.addData(
            "Position",
            "x %.1f  y %.1f  heading %.0f | battery %.1f V".format(
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), battery.volts
            )
        )
        val fileName = csvFile?.file?.name ?: "LOG OFF"
        telemetry.addData("Log", "%s | %d rows".format(fileName, rowsWritten))
        telemetry.update()
    }

    /** Turns a stick into +1 / -1 steps when pushed past halfway, repeating while held. */
    private class StickSteps {
        private val timer = ElapsedTime()
        private var held = 0
        private var repeating = false

        fun update(stick: Double): Int {
            val direction = when {
                stick > 0.6 || (held == 1 && stick > 0.3) -> 1
                stick < -0.6 || (held == -1 && stick < -0.3) -> -1
                else -> 0
            }
            if (direction == 0) {
                held = 0
                return 0
            }
            if (direction != held) {
                held = direction
                repeating = false
                timer.reset()
                return direction
            }
            if (timer.seconds() >= if (repeating) 0.1 else 0.4) {
                repeating = true
                timer.reset()
                return direction
            }
            return 0
        }
    }

    companion object {
        private const val TURRET_MANUAL_TURN_DPS = 60.0
        private const val HOOD_MANUAL_SPEED = 0.5
        private const val HOOD_STICK_DEADBAND = 0.1

        val COLUMNS = listOf(
            "run", "config", "group", "t_s", "cell",
            "distance_in", "off_axis_deg",
            "x_in", "y_in", "heading_deg",
            "turret_deg", "turret_trim_deg",
            "target_rpm", "launch_rpm", "hood_pos", "hood_deg",
            "battery_v", "made_of_4", "hit_rate",
        )
    }
}
