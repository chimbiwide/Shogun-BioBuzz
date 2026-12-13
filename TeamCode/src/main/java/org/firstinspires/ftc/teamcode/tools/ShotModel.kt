package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.internal.system.AppUtil
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.game.ShotFeatures
import org.firstinspires.ftc.teamcode.ml.Mlp
import org.json.JSONObject
import java.io.File

/**
 * Shooter MLP inference matching `../shot-model/train.py`.
 *
 * Architecture: `3 -> 16 (tanh) -> 16 (tanh) -> 2 (linear)` (also supports legacy 2-input models)
 * Inputs:  `[distance_in, off_axis_deg, battery_v]`
 * Outputs: `[launch_rpm, hood_pos]`
 *
 * Clamps battery voltage into the trained battery domain (so a freshly charged battery still uses
 * the MLP instead of falling back to [ShotTable]), clamps outputs to safe hardware/model limits,
 * and falls back to [ShotTable] whenever distance/off-axis are outside [domain] or an output is non-finite.
 */
class ShotModel(
    val mlp: Mlp,
    val domain: Domain = Domain(),
    val clamps: Clamps = Clamps(),
    val configTag: String = RobotConstants.SHOOTER_CONFIG_TAG,
) {
    data class Domain(
        val distanceMinIn: Double = 18.0,
        val distanceMaxIn: Double = 130.0,
        val offAxisMinDeg: Double = 0.0,
        val offAxisMaxDeg: Double = 90.0,
        val batteryMinV: Double = 5.0,
        val batteryMaxV: Double = 16.0,
    ) {
        fun contains(distanceInches: Double, offAxisDegrees: Double): Boolean {
            return distanceInches in distanceMinIn..distanceMaxIn &&
                offAxisDegrees in offAxisMinDeg..offAxisMaxDeg
        }

        fun clampBattery(batteryVolts: Double): Double {
            return batteryVolts.coerceIn(batteryMinV, batteryMaxV)
        }
    }

    data class Clamps(
        val rpmMin: Double = 0.0,
        val rpmMax: Double = RobotConstants.SET_MAX_RPM,
        val hoodMin: Double = RobotConstants.HOOD_MIN_POSITION,
        val hoodMax: Double = RobotConstants.HOOD_MAX_POSITION,
    )

    private val inputBuffer = DoubleArray(mlp.inputSize)
    private val outputBuffer = DoubleArray(2)

    /** True when this model expects `battery_v` as its 3rd input. */
    val usesBattery: Boolean
        get() = mlp.inputSize >= 3

    init {
        require(mlp.inputSize == 2 || mlp.inputSize == 3) {
            "ShotModel expects 2 or 3 inputs [distance_in, off_axis_deg(, battery_v)], got ${mlp.inputSize}"
        }
        require(mlp.outputSize == 2) {
            "ShotModel expects 2 outputs [launch_rpm, hood_pos], got ${mlp.outputSize}"
        }
    }

    /** True if the last [predict] call used the MLP; false if it fell back to [ShotTable]. */
    var lastUsedModel: Boolean = false
        private set

    fun isInDomain(distanceInches: Double, offAxisDegrees: Double): Boolean {
        return distanceInches.isFinite() &&
            offAxisDegrees.isFinite() &&
            domain.contains(distanceInches, offAxisDegrees)
    }

    /** Predicts `(flywheelRpm, hoodPosition)` for [features] and [batteryVolts], falling back to [ShotTable] if out of domain. */
    fun predict(features: ShotFeatures, batteryVolts: Double = DEFAULT_BATTERY_VOLTS): ShotSetting {
        return predict(features.distanceInches, features.offAxisDegrees, batteryVolts)
    }

    /**
     * Runs the forward pass on `[distanceInches, offAxisDegrees, batteryVolts]`, clamps to safe limits,
     * and falls back to [ShotTable.lookUp] if distance/off-axis are out of [domain] or output is non-finite.
     */
    fun predict(
        distanceInches: Double,
        offAxisDegrees: Double,
        batteryVolts: Double = DEFAULT_BATTERY_VOLTS,
    ): ShotSetting {
        if (!isInDomain(distanceInches, offAxisDegrees)) {
            lastUsedModel = false
            return ShotTable.lookUp(distanceInches)
        }

        inputBuffer[0] = distanceInches
        inputBuffer[1] = offAxisDegrees
        if (usesBattery) {
            val rawBattery = if (batteryVolts.isFinite() && batteryVolts > 0.0) {
                batteryVolts
            } else {
                mlp.inputScaler?.mean?.getOrNull(2) ?: DEFAULT_BATTERY_VOLTS
            }
            inputBuffer[2] = domain.clampBattery(rawBattery)
        }
        mlp.forward(inputBuffer, outputBuffer)

        val rawRpm = outputBuffer[0]
        val rawHood = outputBuffer[1]
        if (!rawRpm.isFinite() || !rawHood.isFinite()) {
            lastUsedModel = false
            return ShotTable.lookUp(distanceInches)
        }

        val minRpm = maxOf(0.0, clamps.rpmMin)
        val maxRpm = minOf(RobotConstants.SET_MAX_RPM, clamps.rpmMax)
        val minHood = maxOf(RobotConstants.HOOD_MIN_POSITION, clamps.hoodMin)
        val maxHood = minOf(RobotConstants.HOOD_MAX_POSITION, clamps.hoodMax)

        val rpm = rawRpm.coerceIn(minRpm, maxRpm)
        val hood = rawHood.coerceIn(minHood, maxHood)
        lastUsedModel = true
        return ShotSetting(distanceInches, rpm, hood)
    }

    companion object {
        const val DEFAULT_FILE_NAME = "model_weights.json"
        const val DEFAULT_BATTERY_VOLTS = 12.0

        /** Default file location on the Control Hub: `/sdcard/FIRST/data/model_weights.json`. */
        fun defaultFile(): File = File(AppUtil.ROBOT_DATA_DIR, DEFAULT_FILE_NAME)

        /** Parses the `outputs/model_weights.json` file exported by `../shot-model/train.py`. */
        fun fromJson(json: String): ShotModel {
            val root = JSONObject(json)
            val mlp = Mlp.fromJsonObject(root)

            val domainObj = root.optJSONObject("domain")
            val domain = if (domainObj != null) {
                Domain(
                    distanceMinIn = domainObj.getDouble("distance_min_in"),
                    distanceMaxIn = domainObj.getDouble("distance_max_in"),
                    offAxisMinDeg = domainObj.getDouble("off_axis_min_deg"),
                    offAxisMaxDeg = domainObj.getDouble("off_axis_max_deg"),
                    batteryMinV = domainObj.optDouble("battery_min_v", 5.0),
                    batteryMaxV = domainObj.optDouble("battery_max_v", 16.0),
                )
            } else {
                Domain()
            }

            val clampsObj = root.optJSONObject("clamps")
            val clamps = if (clampsObj != null) {
                Clamps(
                    rpmMin = clampsObj.optDouble("rpm_min", 0.0),
                    rpmMax = clampsObj.optDouble("rpm_max", RobotConstants.SET_MAX_RPM),
                    hoodMin = clampsObj.optDouble("hood_min", RobotConstants.HOOD_MIN_POSITION),
                    hoodMax = clampsObj.optDouble("hood_max", RobotConstants.HOOD_MAX_POSITION),
                )
            } else {
                Clamps()
            }

            val configTag = root.optString("config", RobotConstants.SHOOTER_CONFIG_TAG)
            return ShotModel(mlp, domain, clamps, configTag)
        }

        fun fromFile(file: File): ShotModel = fromJson(file.readText())

        /** Loads from [file] on disk, returning null if missing or invalid. */
        fun tryLoad(file: File = defaultFile()): ShotModel? {
            if (!file.exists()) return null
            return try {
                fromFile(file)
            } catch (_: Exception) {
                null
            }
        }

        /** Loads from `TeamCode/src/main/assets/[assetName]` bundled in the APK, returning null if absent. */
        fun tryLoadFromAssets(hardwareMap: HardwareMap, assetName: String = DEFAULT_FILE_NAME): ShotModel? {
            return try {
                val json = hardwareMap.appContext.assets.open(assetName).bufferedReader().use { it.readText() }
                fromJson(json)
            } catch (_: Exception) {
                null
            }
        }

        /**
         * Loads the shot model from `/sdcard/FIRST/data/model_weights.json` first (so you can
         * `adb push` updated weights without rebuilding), falling back to APK assets
         * (`TeamCode/src/main/assets/model_weights.json`), or null if neither exists.
         */
        fun tryLoadDefault(hardwareMap: HardwareMap): ShotModel? {
            return tryLoad(defaultFile()) ?: tryLoadFromAssets(hardwareMap, DEFAULT_FILE_NAME)
        }
    }
}
