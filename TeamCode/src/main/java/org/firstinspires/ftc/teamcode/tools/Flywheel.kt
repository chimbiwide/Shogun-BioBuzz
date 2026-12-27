package org.firstinspires.ftc.teamcode.tools

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import kotlin.math.abs

/**
 * The flywheel: two bare motors on one shaft (`RUN_WITHOUT_ENCODER`, `FLOAT`).
 *
 *   setPower(0.6) ...... both motors get 0.6 power directly (open-loop, disables velocity controller).
 *   setRpm(2100.0) ..... runs one step of [FlywheelController]: dual-timescale voltage-compensated
 *                        feedforward (`kS + kV`), error-scheduled velocity EMA, bang-bang spin-up &
 *                        Gen-5 drop-lock recovery, anti-plugging `[0, 1]` clamp, and write caching.
 *   currentRpm() ....... raw shaft speed in RPM (with automatic failover to motor2 encoder if motor1 drops out).
 *
 * Includes two dual-motor safety guards:
 *  - Backup encoder failover (4410 BioBuzz): automatically switches to motor2's encoder if motor1 reads 0 while spinning.
 *  - Motor-fight cutoff (BioHORS): cuts motor2 to 0 if the two encoders spin in opposite directions under load.
 */
class Flywheel(
    hardwareMap: HardwareMap,
    flywheel1: String = RobotConstants.FLYWHEEL_MOTOR_1,
    flywheel2: String = RobotConstants.FLYWHEEL_MOTOR_2,
    direction: DcMotorSimple.Direction =
        if (RobotConstants.FLYWHEEL_REVERSED) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD,
    private val battery: Battery = Battery(hardwareMap),
) {
    val motor1: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, flywheel1)
    val motor2: DcMotorEx = hardwareMap.get(DcMotorEx::class.java, flywheel2)

    val controller = FlywheelController(
        ticksPerRev = RobotConstants.FLYWHEEL_TICKS_PER_REV,
        kS = RobotConstants.FLYWHEEL_KS,
        kV = RobotConstants.FLYWHEEL_KV,
        kP = RobotConstants.FLYWHEEL_P,
        kI = RobotConstants.FLYWHEEL_I,
        maxIntegralOutput = RobotConstants.FLYWHEEL_MAX_I_OUTPUT,
        nominalVoltage = RobotConstants.FLYWHEEL_NOMINAL_VOLTAGE,
        bangBangThresholdRpm = RobotConstants.FLYWHEEL_BANG_BANG_RPM,
        dropArmRpm = RobotConstants.FLYWHEEL_DROP_ARM_RPM,
        dropTriggerRpm = RobotConstants.FLYWHEEL_DROP_TRIGGER_RPM,
        dropReleaseRpm = RobotConstants.FLYWHEEL_DROP_RELEASE_RPM,
        dropMaxHoldSeconds = RobotConstants.FLYWHEEL_DROP_MAX_HOLD_SECONDS,
    )

    private val motor1Cache = MotorPowerCache(RobotConstants.FLYWHEEL_WRITE_CACHE_DELTA)
    private val motor2Cache = MotorPowerCache(RobotConstants.FLYWHEEL_WRITE_CACHE_DELTA)

    /** The power we last commanded (-1 to 1 in open-loop; 0 to 1 in velocity control). */
    var power: Double = 0.0
        private set

    /** The speed setRpm() is holding, in RPM. 0 after setPower() or stop(). */
    var targetRpm: Double = 0.0
        private set

    /** target - current at the last setRpm() step (RPM). */
    var errorRpm: Double = 0.0
        private set

    /** Current state of [FlywheelController] (`OFF`, `SPINUP`, `DROP_LOCK`, `HOLD`). */
    val mode: FlywheelController.Mode
        get() = controller.mode

    /** Last applied battery voltage feedforward scale factor. */
    val voltageScale: Double
        get() = controller.lastVoltageScale

    /** True if motor1's encoder dropped out and speed control failed over to motor2's encoder. */
    var usingBackupEncoder: Boolean = false
        private set

    /** True if motor1 and motor2 encoders spun in opposite directions under load; motor2 is latched off. */
    var secondMotorFault: Boolean = false
        private set

    private val stepTimer = ElapsedTime()
    private var hasStepped = false
    private var primaryDeadSeconds = 0.0
    private var fightSeconds = 0.0

    init {
        motor1.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
        motor2.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT

        motor1.direction = direction
        motor2.direction = direction

        motor1.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        motor2.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }

    /** Both motors get this power (-1 to 1) directly. Resets velocity control. */
    fun setPower(newPower: Double) {
        targetRpm = 0.0
        errorRpm = 0.0
        hasStepped = false
        controller.reset()
        send(newPower.coerceIn(-1.0, 1.0))
    }

    /**
     * One step of closed-loop velocity control toward [rpm]. `rpm <= 0` coasts (`0.0` power).
     * Pass [batteryVolts] if already polled this loop; otherwise uses the internal 10 Hz [battery].
     */
    fun setRpm(rpm: Double, batteryVolts: Double = Double.NaN) {
        if (rpm <= 0.0 || !rpm.isFinite()) {
            setPower(0.0)
            return
        }

        val dt = if (!hasStepped) {
            hasStepped = true
            stepTimer.reset()
            0.02
        } else {
            val elapsed = stepTimer.seconds()
            stepTimer.reset()
            if (elapsed <= 0.0 || elapsed > 0.1) 0.02 else elapsed
        }

        val volts = if (batteryVolts.isFinite() && batteryVolts > 0.0) {
            batteryVolts
        } else {
            battery.update()
            battery.volts
        }

        val measuredTps = readVelocityTpsAndCheckHealth(dt)
        targetRpm = rpm
        val newPower = controller.calculate(
            desiredRpm = rpm,
            measuredVelocityTps = measuredTps,
            batteryVolts = volts,
            dtSeconds = dt,
        )
        errorRpm = controller.errorRpm
        send(newPower)
    }

    /** Raw measured shaft velocity in ticks/s (with automatic failover to motor2 if motor1 encoder failed). */
    fun currentVelocityTps(): Double {
        return if (usingBackupEncoder) motor2.velocity else motor1.velocity
    }

    /** Raw measured shaft speed in RPM (used by ShotDetector for crisp ball-launch dip detection). */
    fun currentRpm(): Double {
        return controller.tpsToRpm(currentVelocityTps())
    }

    /** Filtered shaft speed in RPM from [FlywheelController]'s error-scheduled velocity EMA. */
    fun filteredRpm(): Double {
        return controller.tpsToRpm(controller.filteredVelocityTps)
    }

    /** True when setRpm() is running and the speed is within FLYWHEEL_RPM_TOLERANCE of target. */
    fun isAtSpeed(): Boolean {
        if (targetRpm <= 0.0) return false
        return abs(currentRpm() - targetRpm) < RobotConstants.FLYWHEEL_RPM_TOLERANCE
    }

    fun stop() {
        setPower(0.0)
    }

    private fun readVelocityTpsAndCheckHealth(dt: Double): Double {
        val v1 = motor1.velocity
        val v2 = motor2.velocity
        val dtSafe = dt.coerceIn(0.0, 0.05)

        // Motor-fight cutoff (BioHORS SecondShooterMotor): opposing velocities under drive power -> cut motor2.
        if (!secondMotorFault && power >= FIGHT_MIN_POWER &&
            ((v1 > FIGHT_MIN_TPS && v2 < -FIGHT_MIN_TPS) || (v1 < -FIGHT_MIN_TPS && v2 > FIGHT_MIN_TPS))
        ) {
            fightSeconds += dtSafe
            if (fightSeconds >= FAULT_DEBOUNCE_SECONDS) {
                secondMotorFault = true
                motor2Cache.write(motor2, 0.0)
            }
        } else {
            fightSeconds = 0.0
        }

        // Backup encoder failover (4410 BioBuzz): if motor1 reads dead while motor2 spins cleanly, fail over.
        if (!usingBackupEncoder && !secondMotorFault &&
            power >= ENCODER_FAILOVER_MIN_POWER && abs(v1) < 1.0 && abs(v2) >= 10.0
        ) {
            primaryDeadSeconds += dtSafe
            if (primaryDeadSeconds >= FAULT_DEBOUNCE_SECONDS) {
                usingBackupEncoder = true
            }
        } else if (abs(v1) >= 10.0) {
            primaryDeadSeconds = 0.0
        }

        return if (usingBackupEncoder) v2 else v1
    }

    private fun send(newPower: Double) {
        power = newPower.coerceIn(-1.0, 1.0)
        motor1Cache.write(motor1, power)
        motor2Cache.write(motor2, if (secondMotorFault) 0.0 else power)
    }

    companion object {
        private const val FIGHT_MIN_POWER = 0.30
        private const val FIGHT_MIN_TPS = 100.0
        private const val ENCODER_FAILOVER_MIN_POWER = 0.25
        private const val FAULT_DEBOUNCE_SECONDS = 0.25
    }
}
