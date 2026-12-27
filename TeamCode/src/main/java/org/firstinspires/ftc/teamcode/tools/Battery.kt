package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants

/**
 * Reads the battery voltage across all hubs (taking the lowest positive rail reading, like 19725 Blue Power).
 * Each reading is a separate hub transaction, so reads are throttled to 10 Hz (`BATTERY_POLL_SECONDS`).
 */
class Battery(hardwareMap: HardwareMap) {
    private val sensors: List<VoltageSensor> = hardwareMap.voltageSensor.toList()
    private val timer = ElapsedTime()

    /** The last reading, in volts (NaN if no positive voltage sensor reading is available). */
    var volts: Double = readMinVoltage()
        private set

    /** Call every loop. */
    fun update() {
        if (timer.seconds() >= RobotConstants.BATTERY_POLL_SECONDS) {
            volts = readMinVoltage()
            timer.reset()
        }
    }

    /** Forces an immediate voltage sample (useful in tuning OpModes like FlywheelSysIdTuner). */
    fun readNow(): Double {
        volts = readMinVoltage()
        timer.reset()
        return volts
    }

    private fun readMinVoltage(): Double {
        var lowest = Double.POSITIVE_INFINITY
        for (sensor in sensors) {
            val v = sensor.voltage
            if (v.isFinite() && v > 0.0 && v < lowest) {
                lowest = v
            }
        }
        return if (lowest.isFinite()) lowest else Double.NaN
    }
}
