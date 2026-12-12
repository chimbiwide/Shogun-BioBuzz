package org.firstinspires.ftc.teamcode.tools

import com.pedropathing.math.Pose
import com.pedropathing.utils.Angle
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.Field
import org.firstinspires.ftc.teamcode.game.HiveCell
import org.firstinspires.ftc.teamcode.game.ShotFeatures

/**
 * Everything that launches POLLEN: flywheel + hood + turret.
 *
 * Every loop, call aimAt(...) (or aimStraight(...) in manual mode). It points the turret,
 * sets the hood, and sets the flywheel speed for the distance to the target.
 *
 * You can also skip all of this and drive the parts yourself: shooter.turret, shooter.hood and
 * shooter.flywheel each send exactly what you ask (see their files). Then do not call aimAt() in the same
 * loop, or it overwrites what you sent.
 */
class Shooter(hardwareMap: HardwareMap) {
    val flywheel = Flywheel(hardwareMap)
    val hood = Hood(hardwareMap)
    val turret = Turret(hardwareMap)

    /** Trained MLP shot model loaded from `model_weights.json`, or null to use [ShotTable]. */
    var shotModel: ShotModel? = if (RobotConstants.USE_SHOT_MODEL) ShotModel.tryLoadDefault(hardwareMap) else null

    /** True if a trained [ShotModel] is loaded. */
    val hasShotModel: Boolean
        get() = shotModel != null

    /** True if the last shot lookup used the MLP (false if using [ShotTable] or out-of-domain fallback). */
    val usingShotModel: Boolean
        get() = shotModel?.lastUsedModel == true

    /** The flywheel only spins when this is true. */
    var isOn = false

    // Small fixes the operator can make during a match.
    var distanceTrimInches = 0.0    // more = shoot as if the target were farther away
    var turretTrimDegrees = 0.0     // more = aim more to the left

    // Added on top of the shot table. Only the Shot Collector changes these (to try nearby settings).
    var rpmOffset = 0.0
    var hoodOffset = 0.0

    // When not null, used instead of the shot table (and the offsets above). Only the Shot Collector's
    // SET mode sets these, so the operator can pick the exact speed and hood for each ball.
    var rpmOverride: Double? = null
    var hoodOverride: Double? = null

    /** Distance from the turret to the target (inches), from the last aim. */
    var distance = 0.0
        private set

    /** Angle around the side of the CELL opening (degrees), from the last aim. */
    var offAxisDegrees = 0.0
        private set

    /** Where the turret wants to point (degrees), before the turret limits. */
    var wantedTurretAngle = 0.0
        private set

    /** Flywheel speed and hood position picked for the current distance. */
    var setting = ShotTable.lookUp(48.0)
        private set

    /**
     * Aim at a CELL's opening from where the robot is now. Call this every loop.
     * (When shooting on the move, target can be a "lead" point next to the opening.)
     * Pass [cell] so [shotModel] can compute exact `off_axis_deg`.
     * Works from anywhere on the field: it does NOT check which side of the CELL the robot is on.
     */
    fun aimAt(robotPose: Pose, target: Pose, cell: HiveCell? = null) {
        val turretSpot = ShotFeatures.turretPosition(robotPose)
        pointTurretAt(robotPose, target)
        offAxisDegrees = if (cell != null) ShotFeatures.offAxisDegrees(turretSpot, target, cell) else 0.0
        useDistance(distance, offAxisDegrees)
    }

    /** Manual mode: point the turret straight ahead and shoot as if the target is this far away. */
    fun aimStraight(distanceInches: Double) {
        wantedTurretAngle = turretTrimDegrees
        turret.setAngle(wantedTurretAngle)
        distance = distanceInches
        offAxisDegrees = 0.0
        useDistance(distance, offAxisDegrees)
    }

    /** Only points the turret at the target (and measures the distance). Does not touch the flywheel or hood. */
    fun pointTurretAt(robotPose: Pose, target: Pose) {
        val turretSpot = ShotFeatures.turretPosition(robotPose)
        // Angle to the target on the field, minus the way the robot faces = angle for the turret.
        // normalizeSigned keeps it between -180 and 180 degrees (so 350 degrees becomes -10).
        val angleOnField = Field.headingTo(turretSpot, target)
        val angleFromFront = Angle.normalizeSigned(angleOnField - robotPose.heading())
        // The turret turns all the way around, so pick the way to get there that suits where it is now.
        wantedTurretAngle = turret.closestAngle(Math.toDegrees(angleFromFront) + turretTrimDegrees)
        turret.setAngle(wantedTurretAngle)
        distance = Field.distance(turretSpot, target)
    }

    /** Distance (inches) from the turret to the target. */
    fun distanceTo(robotPose: Pose, target: Pose): Double {
        return Field.distance(ShotFeatures.turretPosition(robotPose), target)
    }

    /** True if the target is outside the turret's limits (the driver needs to turn the robot). */
    fun targetOutOfReach(): Boolean {
        return !turret.canReach(wantedTurretAngle)
    }

    /** True when it is OK to feed POLLEN into the flywheel. */
    fun isReady(): Boolean {
        return isOn && !targetOutOfReach() && flywheel.isAtSpeed() && turret.isSettled()
    }

    /** What the shooter is waiting for, in a few words. "READY" when isReady() is true. */
    fun status(): String {
        if (!isOn) return "FLYWHEEL OFF"
        if (targetOutOfReach()) return "TURN THE ROBOT: the turret cannot reach"
        if (!flywheel.isAtSpeed()) {
            return "SPINNING UP %.0f / %.0f rpm".format(flywheel.currentRpm(), flywheel.targetRpm)
        }
        if (!turret.isSettled()) return "TURRET MOVING"
        return "READY"
    }

    private fun useDistance(distanceInches: Double, offAxisDeg: Double) {
        val effectiveDistance = distanceInches + distanceTrimInches
        val model = shotModel
        setting = if (model != null) {
            model.predict(effectiveDistance, offAxisDeg)
        } else {
            ShotTable.lookUp(effectiveDistance)
        }
        hood.setPosition(hoodOverride ?: (setting.hoodPosition + hoodOffset))
        if (isOn) {
            flywheel.setRpm(rpmOverride ?: (setting.flywheelRpm + rpmOffset))
        } else {
            flywheel.setRpm(0.0)
        }
    }
}
