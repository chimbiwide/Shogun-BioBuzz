package org.firstinspires.ftc.teamcode.teleOp

import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.auto.Poses.StandardPose
import org.firstinspires.ftc.teamcode.game.Alliance
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.tools.Flower
import org.firstinspires.ftc.teamcode.tools.Hood
import org.firstinspires.ftc.teamcode.tools.Intake
import org.firstinspires.ftc.teamcode.tools.Shooter
import org.firstinspires.ftc.teamcode.tools.Transfer
import java.io.File
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs

/*
 * Auto Planner TeleOp: place the robot wherever you want, drive to each target spot,
 * dial in RPM / hood / aim and test-shoot or intake, then record the pose + hardcoded
 * RPM and hood directly into an AutoPose snippet for teamcode/auto/Poses/.
 *
 * BEFORE START (INIT, gamepad 1):
 *   dpad left / right ... pick starting pose preset (defaults to (60, 7, 90); also has ORIGIN,
 *                         or a known RED/BLUE corner or auto start pose)
 *   dpad up / down ...... when on ORIGIN, rotate starting heading in 90-degree steps
 *
 * GAMEPAD 1 (Driver + Quick Record):
 *   left stick .......... drive
 *   right stick X ....... turn
 *   right bumper ........ hold for slow mode (0.4x)
 *   left bumper ......... hold for fine-adjust mode (0.2x)
 *   left trigger ........ hold for outtake / unjam
 *   square .............. toggle flywheel ON / OFF
 *   cross ............... hold to shoot / feed POLLEN
 *   circle .............. toggle intake ON / OFF
 *   triangle ............ flip flower servo
 *   dpad up / down ...... flywheel RPM (+/- 50)
 *   dpad left / right ... target CELL: LEFT / RIGHT
 *   right trigger ....... RECORD current pose + RPM + hood
 *   share ............... UNDO last recorded pose
 *   options ............. reset odometry back to the chosen start pose
 *
 * GAMEPAD 2 (Operator + Waypoint Controls):
 *   square .............. toggle flywheel ON / OFF
 *   cross ............... hold to shoot / feed POLLEN
 *   left trigger ........ hold for outtake / unjam
 *   left stick Y ........ flywheel RPM (+/- 50)
 *   right stick Y ....... smoothly adjust hood position
 *   left / right bumper . hold to turn / trim turret left / right
 *   circle .............. toggle AUTO vs MANUAL turret aim
 *   right trigger ....... RECORD current pose + RPM + hood
 *   share ............... UNDO last recorded pose
 *   dpad left / right ... pick tag for next point (WAYPOINT, SHOOT, INTAKE, FLOWER, PARK)
 *   dpad up / down ...... scroll recorded points on Driver Station telemetry
 *   triangle ............ toggle ROBOT-CENTRIC vs FIELD-CENTRIC driving
 *   options ............. reset odometry back to the chosen start pose
 *
 * Saved on the Control Hub in /sdcard/FIRST/data/auto_plans/:
 *   plan_<timestamp>.txt  (ready-to-paste AutoPose snippet with hardcoded rpm & hood)
 *   plan_<timestamp>.csv  (spreadsheet table including pose, rpm, hood, turret)
 */
@TeleOp(name = "Auto Planner", group = "BioBuzz Tuning")
class AutoPlanner : OpMode() {
    private data class StartPreset(
        val name: String,
        val alliance: Alliance,
        val pose: Pose,
        val driverHeading: Double,
        val defaultFieldCentric: Boolean,
        val allowHeadingAdjust: Boolean = false,
    )

    private data class RecordedPoint(
        val label: String,
        val x: Double,
        val y: Double,
        val headingDegrees: Double,
        val distanceFromPrev: Double,
        val targetRpm: Double,
        val actualRpm: Double,
        val hoodPosition: Double,
        val turretDegrees: Double,
    )

    private lateinit var hubs: List<LynxModule>
    private lateinit var follower: Follower
    private lateinit var intake: Intake
    private lateinit var transfer: Transfer
    private lateinit var shooter: Shooter
    private lateinit var flower: Flower

    private val startPresets = listOf(
        StartPreset("DEFAULT (60, 7, 90)", Alliance.RED, DEFAULT_START_POSE, 0.0, defaultFieldCentric = true),
        StartPreset("ORIGIN (anywhere)", Alliance.RED, Field.pose(0.0, 0.0, 0.0), 0.0, defaultFieldCentric = false, allowHeadingAdjust = true),
        StartPreset("RED LEFT CORNER", Alliance.RED, Field.cornerPose(Alliance.RED), 0.0, defaultFieldCentric = true),
        StartPreset("RED AUTO START", Alliance.RED, StandardPose.startPose, 0.0, defaultFieldCentric = true),
        StartPreset("BLUE LEFT CORNER", Alliance.BLUE, Field.cornerPose(Alliance.BLUE), PI, defaultFieldCentric = true),
        StartPreset("BLUE AUTO START", Alliance.BLUE, Field.forAlliance(StandardPose.startPose, Alliance.BLUE), PI, defaultFieldCentric = true),
    )

    private val tags = listOf("WAYPOINT", "SHOOT", "INTAKE", "FLOWER", "PARK")
    private val rpmStick = StickSteps()

    private var presetIndex = 0
    private var originHeadingDegrees = 0.0
    private var fieldCentric = false
    private var manualAim = false
    private var intakeOn = false
    private var manualRpm = 1500.0
    private var manualHood = Hood.START_POSITION
    private var alliance = Alliance.RED
    private var cellOnLeft = HiveCell.FAR_SIDE
    private var targetCell = HiveCell.AUDIENCE_SIDE

    private var tagIndex = 0
    private var scrollOffset = 0
    private var lastLoopNanos = 0L
    private var g1RtWasPressed = false
    private var g2RtWasPressed = false

    private var startPose: Pose = DEFAULT_START_POSE
    private val points = mutableListOf<RecordedPoint>()
    private var lastStatus = "Drive, dial RPM/hood, then press RT to record"

    private var planFileBaseName = ""
    private var txtFile: File? = null
    private var csvFile: File? = null
    private var saveOk = false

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
        flower = Flower(hardwareMap)
    }

    override fun init_loop() {
        if (gamepad1.dpadLeftWasPressed()) {
            presetIndex = (presetIndex - 1 + startPresets.size) % startPresets.size
        }
        if (gamepad1.dpadRightWasPressed()) {
            presetIndex = (presetIndex + 1) % startPresets.size
        }
        val headingUp = gamepad1.dpadUpWasPressed()
        val headingDown = gamepad1.dpadDownWasPressed()
        val preset = startPresets[presetIndex]
        if (preset.allowHeadingAdjust) {
            if (headingUp) {
                originHeadingDegrees = normalizeDegrees(originHeadingDegrees + 90.0)
            }
            if (headingDown) {
                originHeadingDegrees = normalizeDegrees(originHeadingDegrees - 90.0)
            }
        }

        val chosen = chosenStartPose()
        telemetry.addData("Start preset (dpad L/R)", preset.name)
        telemetry.addData(
            "Start pose",
            "x %.1f  y %.1f  h %.0f deg".format(Locale.US, chosen.x(), chosen.y(), normalizeDegrees(Math.toDegrees(chosen.heading())))
        )
        if (preset.allowHeadingAdjust) {
            telemetry.addLine("Place the robot anywhere. Optional: dpad U/D rotates start heading by 90 deg.")
        } else {
            telemetry.addLine("Place the robot at ${preset.name}, then press START.")
        }
        telemetry.addLine("After START: Square=flywheel, X=shoot, RT=RECORD, Share=UNDO.")
        telemetry.update()
    }

    override fun start() {
        val preset = startPresets[presetIndex]
        alliance = preset.alliance
        cellOnLeft = if (alliance == Alliance.RED) HiveCell.FAR_SIDE else HiveCell.AUDIENCE_SIDE
        targetCell = Field.startingUpCell(alliance)
        startPose = chosenStartPose()
        fieldCentric = preset.defaultFieldCentric
        manualAim = preset.allowHeadingAdjust
        intakeOn = false
        shooter.isOn = false
        shooter.turretTrimDegrees = 0.0

        points.clear()
        scrollOffset = 0
        lastLoopNanos = System.nanoTime()
        g1RtWasPressed = gamepad1.right_trigger > TRIGGER_THRESHOLD
        g2RtWasPressed = gamepad2.right_trigger > TRIGGER_THRESHOLD
        lastStatus = "Started at ${preset.name}. Press RT to record a waypoint."

        follower.setPose(startPose)
        follower.update()

        prepareOutputFiles()
        saveFiles()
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

        drive(pose)
        controls(pose, dt)

        val target = Field.openingPosition(alliance, targetCell)
        shooter.rpmOverride = manualRpm
        shooter.hoodOverride = manualHood
        if (manualAim) {
            shooter.aimStraight(RobotConstants.MANUAL_DISTANCE_INCHES)
        } else {
            shooter.aimAt(pose, target)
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
        saveFiles()
    }

    private fun chosenStartPose(): Pose {
        val preset = startPresets[presetIndex]
        return if (preset.allowHeadingAdjust) {
            Field.pose(0.0, 0.0, originHeadingDegrees)
        } else {
            preset.pose
        }
    }

    private fun drive(pose: Pose) {
        val forward = -gamepad1.left_stick_y.toDouble()
        val strafe = -gamepad1.left_stick_x.toDouble()
        val turn = -gamepad1.right_stick_x.toDouble()

        val speed = when {
            gamepad1.left_bumper -> FINE_MODE_SPEED
            gamepad1.right_bumper -> RobotConstants.SLOW_MODE_SPEED
            else -> 1.0
        }

        val powers = if (fieldCentric) {
            val driverHeading = startPresets[presetIndex].driverHeading
            ManualDrive.fieldCentric(forward * speed, strafe * speed, turn * speed, pose.heading(), driverHeading)
        } else {
            // Passing 0.0 for both headings gives pure robot-centric driving.
            ManualDrive.fieldCentric(forward * speed, strafe * speed, turn * speed, 0.0, 0.0)
        }
        follower.manual(powers)
    }

    private fun controls(pose: Pose, dt: Double) {
        // Read all edge-triggered buttons unconditionally so edge detectors never go stale.
        val toggleFlywheel = gamepad1.squareWasPressed() or gamepad2.squareWasPressed()
        val toggleIntake = gamepad1.circleWasPressed()
        val flipFlower = gamepad1.triangleWasPressed()
        val rpmUp = gamepad1.dpadUpWasPressed()
        val rpmDown = gamepad1.dpadDownWasPressed()
        val cellLeft = gamepad1.dpadLeftWasPressed()
        val cellRight = gamepad1.dpadRightWasPressed()

        val toggleAimMode = gamepad2.circleWasPressed()
        val toggleDriveMode = gamepad2.triangleWasPressed()
        val tagLeft = gamepad2.dpadLeftWasPressed()
        val tagRight = gamepad2.dpadRightWasPressed()
        val scrollUp = gamepad2.dpadUpWasPressed()
        val scrollDown = gamepad2.dpadDownWasPressed()

        val undoPressed = gamepad1.shareWasPressed() or gamepad2.shareWasPressed()
        val resetPose = gamepad1.optionsWasPressed() or gamepad2.optionsWasPressed()

        val g1RtDown = gamepad1.right_trigger > TRIGGER_THRESHOLD
        val g2RtDown = gamepad2.right_trigger > TRIGGER_THRESHOLD
        val recordPressed = (g1RtDown && !g1RtWasPressed) || (g2RtDown && !g2RtWasPressed)
        g1RtWasPressed = g1RtDown
        g2RtWasPressed = g2RtDown

        // Flywheel toggle
        if (toggleFlywheel) {
            shooter.isOn = !shooter.isOn
        }

        // Intake toggle
        if (toggleIntake) {
            intakeOn = !intakeOn
        }

        // Flower servo flip
        if (flipFlower) {
            flower.flip()
        }

        // Target cell switch (gamepad 1 dpad left / right)
        if (cellLeft) {
            targetCell = cellOnLeft
        }
        if (cellRight) {
            targetCell = cellOnLeft.other()
        }

        // Flywheel RPM (+/- 50): gamepad 1 dpad up/down OR gamepad 2 left stick Y
        if (rpmUp) {
            manualRpm = (manualRpm + RobotConstants.SET_RPM_STEP).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
        }
        if (rpmDown) {
            manualRpm = (manualRpm - RobotConstants.SET_RPM_STEP).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
        }
        val rpmSteps = rpmStick.update(-gamepad2.left_stick_y.toDouble())
        if (rpmSteps != 0) {
            manualRpm = (manualRpm + rpmSteps * RobotConstants.SET_RPM_STEP).coerceIn(0.0, RobotConstants.SET_MAX_RPM)
        }

        // Smooth hood position adjustment (gamepad 2 right stick Y, matches ShotCollector)
        val hoodInput = gamepad2.right_stick_y.toDouble()
        if (abs(hoodInput) > HOOD_STICK_DEADBAND) {
            manualHood = (manualHood + hoodInput * HOOD_MANUAL_SPEED * dt)
                .coerceIn(RobotConstants.HOOD_MIN_POSITION, RobotConstants.HOOD_MAX_POSITION)
        }

        // Turret auto / manual toggle (gamepad 2 circle, matches QualTele)
        if (toggleAimMode) {
            manualAim = !manualAim
            if (manualAim) {
                shooter.turretTrimDegrees = shooter.turret.angleDegrees
                gamepad2.rumbleBlips(2)
            } else {
                shooter.turretTrimDegrees = 0.0
                gamepad2.rumble(250)
            }
            lastStatus = "Turret aim: ${if (manualAim) "MANUAL" else "AUTO"}"
        }

        // Turret smooth turn / trim (gamepad 2 bumpers)
        val turretTurn = (if (gamepad2.left_bumper) 1.0 else 0.0) - (if (gamepad2.right_bumper) 1.0 else 0.0)
        if (turretTurn != 0.0) {
            shooter.turretTrimDegrees += turretTurn * TURRET_MANUAL_TURN_DPS * dt
            if (manualAim) {
                shooter.turretTrimDegrees = shooter.turretTrimDegrees.coerceIn(
                    shooter.turret.minDegrees, shooter.turret.maxDegrees
                )
            }
        }

        // Waypoint tag selector (gamepad 2 dpad left / right)
        if (tagLeft) {
            tagIndex = (tagIndex - 1 + tags.size) % tags.size
        }
        if (tagRight) {
            tagIndex = (tagIndex + 1) % tags.size
        }

        // Drive mode toggle (gamepad 2 triangle)
        if (toggleDriveMode) {
            fieldCentric = !fieldCentric
            lastStatus = "Drive mode: ${if (fieldCentric) "FIELD-CENTRIC" else "ROBOT-CENTRIC"}"
        }

        // Reset odometry to start pose (options on g1 or g2)
        if (resetPose) {
            follower.setPose(startPose)
            gamepad1.rumble(300)
            gamepad2.rumble(300)
            lastStatus = "Pose reset to start (${formatPose(startPose)})"
        }

        // Record / Undo waypoint
        if (recordPressed) {
            recordPoint(pose)
        }
        if (undoPressed) {
            undoLastPoint()
        }

        // Scroll recorded waypoints (gamepad 2 dpad up / down)
        val maxScroll = (points.size - VISIBLE_POINTS).coerceAtLeast(0)
        if (scrollUp) {
            scrollOffset = (scrollOffset - 1).coerceIn(0, maxScroll)
        }
        if (scrollDown) {
            scrollOffset = (scrollOffset + 1).coerceIn(0, maxScroll)
        }
    }

    private fun intakeAndShoot() {
        val outtake = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed
        val shoot = gamepad1.cross || gamepad2.cross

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

    private fun recordPoint(pose: Pose) {
        val prevPose = lastRecordedPose()
        val dist = Field.distance(prevPose, pose)
        val headingDeg = cleanZero(normalizeDegrees(Math.toDegrees(pose.heading())))
        val point = RecordedPoint(
            label = tags[tagIndex],
            x = cleanZero(pose.x()),
            y = cleanZero(pose.y()),
            headingDegrees = headingDeg,
            distanceFromPrev = dist,
            targetRpm = manualRpm,
            actualRpm = shooter.flywheel.currentRpm(),
            hoodPosition = manualHood,
            turretDegrees = shooter.turret.angleDegrees,
        )
        points.add(point)
        scrollOffset = (points.size - VISIBLE_POINTS).coerceAtLeast(0)
        saveFiles()

        gamepad1.rumbleBlips(1)
        gamepad2.rumbleBlips(1)
        lastStatus = "Recorded #%d [%s]: (%.1f, %.1f, %.1f deg) | %.0f rpm, hood %.2f".format(
            Locale.US, points.size, point.label, point.x, point.y, point.headingDegrees, point.targetRpm, point.hoodPosition
        )
    }

    private fun undoLastPoint() {
        if (points.isEmpty()) {
            lastStatus = "Nothing to undo"
            return
        }
        val removed = points.removeAt(points.size - 1)
        scrollOffset = (points.size - VISIBLE_POINTS).coerceAtLeast(0)
        saveFiles()

        gamepad1.rumbleBlips(2)
        gamepad2.rumbleBlips(2)
        lastStatus = "Undid #%d [%s] (%.1f, %.1f)".format(
            Locale.US, points.size + 1, removed.label, removed.x, removed.y
        )
    }

    private fun lastRecordedPose(): Pose {
        val last = points.lastOrNull() ?: return startPose
        return Field.pose(last.x, last.y, last.headingDegrees)
    }

    private fun showTelemetry(pose: Pose) {
        val headingDeg = cleanZero(normalizeDegrees(Math.toDegrees(pose.heading())))
        val distFromPrev = Field.distance(lastRecordedPose(), pose)
        val prevName = if (points.isEmpty()) "START" else "#${points.size}"
        val cellSide = if (targetCell == cellOnLeft) "LEFT" else "RIGHT"

        val shooterStatus = when {
            !shooter.isOn -> "FLYWHEEL OFF"
            !manualAim && shooter.targetOutOfReach() -> "TURN THE ROBOT"
            else -> "ON"
        }

        telemetry.addData("Status", lastStatus)
        telemetry.addData(
            "Live",
            "x %.1f  y %.1f  h %.1f deg | +%.1f in from %s".format(
                Locale.US, cleanZero(pose.x()), cleanZero(pose.y()), headingDeg, distFromPrev, prevName
            )
        )
        telemetry.addData(
            "Flywheel",
            "%.0f / %.0f rpm (%s) | hood %.2f".format(
                Locale.US, shooter.flywheel.currentRpm(), manualRpm, shooterStatus, manualHood
            )
        )
        telemetry.addData(
            "Aim",
            "%s | %s %s (%.0f in) | turret %.0f deg (trim %+.0f)".format(
                Locale.US,
                if (manualAim) "MANUAL" else "AUTO",
                alliance,
                cellSide,
                shooter.distance,
                shooter.turret.angleDegrees,
                shooter.turretTrimDegrees
            )
        )
        telemetry.addData(
            "Mechanisms",
            "Intake %s | Flower %.2f | Drive %s".format(
                Locale.US,
                if (intakeOn) "ON" else "OFF",
                flower.position,
                if (fieldCentric) "FIELD" else "ROBOT"
            )
        )
        telemetry.addData(
            "Record",
            "RT=record [%s] (g2 dpad L/R) | Share=undo | File: %s".format(
                tags[tagIndex],
                if (saveOk) "$planFileBaseName.txt (${points.size})" else "SAVE FAILED"
            )
        )

        telemetry.addLine("--- Start & Recorded Points (g2 dpad U/D to scroll) ---")
        telemetry.addLine("START (${startPresets[presetIndex].name}): ${formatPose(startPose)}")

        if (points.isEmpty()) {
            telemetry.addLine("  (none yet - drive, dial RPM/hood, press RT to record)")
        } else {
            val end = (scrollOffset + VISIBLE_POINTS).coerceAtMost(points.size)
            if (scrollOffset > 0) {
                telemetry.addLine("  ... $scrollOffset earlier point(s) above ...")
            }
            for (i in scrollOffset until end) {
                val p = points[i]
                val shotInfo = if (p.label == "SHOOT") {
                    " | %.0f rpm, hood %.2f".format(Locale.US, p.targetRpm, p.hoodPosition)
                } else {
                    ""
                }
                telemetry.addLine(
                    "#%d [%s]: (%.1f, %.1f, %.1f deg) +%.1f in%s".format(
                        Locale.US, i + 1, p.label, p.x, p.y, p.headingDegrees, p.distanceFromPrev, shotInfo
                    )
                )
            }
            if (end < points.size) {
                telemetry.addLine("  ... ${points.size - end} more point(s) below ...")
            }
        }
        telemetry.update()
    }

    private fun prepareOutputFiles() {
        try {
            val folder = File(AppUtil.ROBOT_DATA_DIR, "auto_plans")
            folder.mkdirs()
            val time = SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(Date())
            var base = "plan_$time"
            var copy = 2
            while (File(folder, "$base.txt").exists() || File(folder, "$base.csv").exists()) {
                base = "plan_${time}_$copy"
                copy += 1
            }
            planFileBaseName = base
            txtFile = File(folder, "$base.txt")
            csvFile = File(folder, "$base.csv")
            saveOk = true
        } catch (e: IOException) {
            txtFile = null
            csvFile = null
            saveOk = false
        }
    }

    private fun saveFiles() {
        val txt = txtFile ?: return
        val csv = csvFile ?: return
        try {
            txt.writeText(buildKotlinReport())
            csv.writeText(buildCsvReport())
            saveOk = true
        } catch (e: IOException) {
            saveOk = false
        }
    }

    private fun buildKotlinReport(): String {
        val preset = startPresets[presetIndex]
        val startHeading = cleanZero(normalizeDegrees(Math.toDegrees(startPose.heading())))
        val sb = StringBuilder()
        sb.appendLine("// Auto Planner: $planFileBaseName")
        sb.appendLine("// Start preset: ${preset.name}")
        sb.appendLine("// Pull from Control Hub: adb pull /sdcard/FIRST/data/auto_plans .")
        sb.appendLine("// Paste into a new AutoPose object in teamcode/auto/Poses/:")
        sb.appendLine()
        sb.appendLine(
            "override val startPose: Pose = Field.pose(%.1f, %.1f, %.1f)".format(
                Locale.US, cleanZero(startPose.x()), cleanZero(startPose.y()), startHeading
            )
        )
        sb.appendLine()
        sb.appendLine("override val steps: List<AutoStep> = listOf(")
        for ((index, p) in points.withIndex()) {
            val actionPart = when (p.label) {
                "SHOOT" -> ", action = AutoAction.SHOOT(rpm = %.0f.0, hood = %.2f)".format(
                    Locale.US, p.targetRpm, p.hoodPosition
                )
                "INTAKE" -> ", action = AutoAction.INTAKE(), slow = true, intakeWhileDriving = true"
                "FLOWER" -> ", action = AutoAction.FLIP_FLOWER"
                else -> ""
            }
            sb.appendLine(
                "    AutoStep(Field.pose(%.1f, %.1f, %.1f)%s), // #%d %s (+%.1f in | rpm=%.0f, hood=%.2f, turret=%.0f deg)".format(
                    Locale.US,
                    p.x,
                    p.y,
                    p.headingDegrees,
                    actionPart,
                    index + 1,
                    p.label,
                    p.distanceFromPrev,
                    p.targetRpm,
                    p.hoodPosition,
                    p.turretDegrees
                )
            )
        }
        sb.appendLine(")")
        return sb.toString()
    }

    private fun buildCsvReport(): String {
        val startHeading = cleanZero(normalizeDegrees(Math.toDegrees(startPose.heading())))
        val sb = StringBuilder()
        sb.appendLine("index,label,x_in,y_in,heading_deg,dist_from_prev_in,target_rpm,actual_rpm,hood_pos,turret_deg")
        sb.appendLine(
            "0,START,%.2f,%.2f,%.2f,0.00,%.1f,%.1f,%.3f,%.1f".format(
                Locale.US,
                cleanZero(startPose.x()),
                cleanZero(startPose.y()),
                startHeading,
                manualRpm,
                0.0,
                manualHood,
                0.0
            )
        )
        for ((index, p) in points.withIndex()) {
            sb.appendLine(
                "%d,%s,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.3f,%.1f".format(
                    Locale.US,
                    index + 1,
                    p.label,
                    p.x,
                    p.y,
                    p.headingDegrees,
                    p.distanceFromPrev,
                    p.targetRpm,
                    p.actualRpm,
                    p.hoodPosition,
                    p.turretDegrees
                )
            )
        }
        return sb.toString()
    }

    private fun formatPose(pose: Pose): String {
        val h = cleanZero(normalizeDegrees(Math.toDegrees(pose.heading())))
        return "(%.1f, %.1f, %.1f deg)".format(Locale.US, cleanZero(pose.x()), cleanZero(pose.y()), h)
    }

    private fun normalizeDegrees(degrees: Double): Double {
        return Math.toDegrees(Angle.normalizeSigned(Math.toRadians(degrees)))
    }

    private fun cleanZero(value: Double): Double {
        return if (abs(value) < 0.05) 0.0 else value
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
        private val DEFAULT_START_POSE: Pose = Field.pose(60.0, 7.0, 90.0)
        private const val FINE_MODE_SPEED = 0.2
        private const val TURRET_MANUAL_TURN_DPS = 60.0
        private const val HOOD_MANUAL_SPEED = 0.5
        private const val HOOD_STICK_DEADBAND = 0.1
        private const val TRIGGER_THRESHOLD = 0.5f
        private const val VISIBLE_POINTS = 5
    }
}
