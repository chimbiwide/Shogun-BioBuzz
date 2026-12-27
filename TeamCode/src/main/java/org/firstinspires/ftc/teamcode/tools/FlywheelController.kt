package org.firstinspires.ftc.teamcode.tools

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Pure-math flywheel velocity controller for dual bare motors in `RUN_WITHOUT_ENCODER`.
 *
 * Combines proven FTC competition techniques:
 *  - Voltage-compensated `kS + kV * target` feedforward with dual-timescale bus voltage filtering
 *    (19725 Blue Power): slow voltage EMA freezes during off-band shot sag so recovery never overshoots,
 *    while fast voltage EMA kicks in when underspeed to immediately compensate for heavy load sag.
 *  - Error-scheduled velocity EMA (19725 Blue Power): smooths 28-TPR hub velocity quantization (~43 RPM steps)
 *    during steady hold without lagging during rapid spin-up or ball-launch dips.
 *  - Bang-bang spin-up & Gen-5 drop-lock recovery (19725 / 12649 / 16010): slams full `1.0` power when
 *    error exceeds [bangBangThresholdRpm] or a shot drop is detected, recovering between shots in ~0.2 s.
 *  - Conditional anti-windup integral (gated strictly inside steady band, clamped to ±[maxIntegralOutput],
 *    reset on target change) + zero derivative kick (`kD` omitted on noisy quantized encoder ticks).
 *  - Anti-plugging `[0.0, 1.0]` output clamp (BioHORS / 11138 / 19725): never actively reverse-brakes
 *    a coasting flywheel.
 */
class FlywheelController(
    val ticksPerRev: Double,
    val kS: Double,
    val kV: Double,
    val kP: Double,
    val kI: Double = 0.0,
    val maxIntegralOutput: Double = 0.15,
    val nominalVoltage: Double = 12.0,
    val minVoltageScale: Double = 0.85,
    val maxVoltageScale: Double = 1.25,
    val bangBangThresholdRpm: Double = 120.0,
    val dropArmRpm: Double = 60.0,
    val dropTriggerRpm: Double = 80.0,
    val dropReleaseRpm: Double = 45.0,
    val dropMaxHoldSeconds: Double = 0.30,
    val settleBandFraction: Double = 0.02,
    val minSettleBandTps: Double = 40.0,
    val tauVelSlowSeconds: Double = 0.045,
    val tauVelFastSeconds: Double = 0.010,
    val tauBusSlowSeconds: Double = 1.0,
    val tauBusFastSeconds: Double = 0.08,
) {
    enum class Mode { OFF, SPINUP, DROP_LOCK, HOLD, COAST }

    var mode: Mode = Mode.OFF
        private set

    var targetRpm: Double = 0.0
        private set

    var filteredVelocityTps: Double = 0.0
        private set

    var busVoltageSlow: Double = nominalVoltage
        private set

    var busVoltageFast: Double = nominalVoltage
        private set

    var lastVoltageScale: Double = 1.0
        private set

    var errorRpm: Double = 0.0
        private set

    private var hasVelocitySample = false
    private var hasVoltageSample = false
    private var integral = 0.0
    private var dropArmed = false
    private var dropLockElapsed = 0.0

    fun reset() {
        mode = Mode.OFF
        targetRpm = 0.0
        errorRpm = 0.0
        integral = 0.0
        dropArmed = false
        dropLockElapsed = 0.0
        hasVelocitySample = false
    }

    /**
     * Computes the next motor duty cycle in `[0.0, 1.0]`.
     *
     * @param desiredRpm target flywheel speed in RPM (`<= 0` coasts to `0.0`)
     * @param measuredVelocityTps current raw encoder velocity in ticks per second
     * @param batteryVolts current battery voltage in volts (NaN or non-positive falls back to [nominalVoltage])
     * @param dtSeconds elapsed time since previous call in seconds
     */
    fun calculate(
        desiredRpm: Double,
        measuredVelocityTps: Double,
        batteryVolts: Double,
        dtSeconds: Double,
    ): Double {
        val dt = if (dtSeconds.isFinite() && dtSeconds > 0.0 && dtSeconds <= 0.1) dtSeconds else 0.02

        if (desiredRpm <= 0.0 || !desiredRpm.isFinite()) {
            updateVoltageFilters(batteryVolts, dt, freezeSlow = false)
            mode = Mode.OFF
            targetRpm = 0.0
            errorRpm = 0.0
            integral = 0.0
            dropArmed = false
            dropLockElapsed = 0.0
            filteredVelocityTps = measuredVelocityTps
            hasVelocitySample = true
            return 0.0
        }

        // Reset integral and drop-lock cleanly on meaningful setpoint changes so stale windup never fights a new target.
        if (abs(desiredRpm - targetRpm) > 25.0) {
            integral = 0.0
            dropArmed = false
            dropLockElapsed = 0.0
        }
        targetRpm = desiredRpm

        val targetTps = rpmToTps(desiredRpm)
        val rawErrorTps = targetTps - measuredVelocityTps
        val rawErrorRpm = tpsToRpm(rawErrorTps)
        errorRpm = rawErrorRpm

        // 1. Error-scheduled velocity EMA (smooths ~43 RPM encoder quantization at hold, fast when recovering).
        val settleBandTps = max(settleBandFraction * targetTps, minSettleBandTps)
        if (!hasVelocitySample) {
            filteredVelocityTps = measuredVelocityTps
            hasVelocitySample = true
        } else {
            val blend = ((abs(rawErrorTps) - 0.5 * settleBandTps) / settleBandTps).coerceIn(0.0, 1.0)
            val tauVel = tauVelSlowSeconds + blend * (tauVelFastSeconds - tauVelSlowSeconds)
            val alpha = dt / (tauVel + dt)
            filteredVelocityTps += alpha * (measuredVelocityTps - filteredVelocityTps)
        }

        // 2. Dual-timescale battery voltage filter (freeze slow leg off-band; use fast leg when underspeed).
        val offBand = abs(rawErrorTps) >= settleBandTps
        updateVoltageFilters(batteryVolts, dt, freezeSlow = offBand)
        val effectiveVolts = if (offBand && rawErrorTps > 0.0) {
            min(busVoltageFast, busVoltageSlow)
        } else {
            busVoltageSlow
        }
        lastVoltageScale = if (effectiveVolts > 6.0) {
            (nominalVoltage / effectiveVolts).coerceIn(minVoltageScale, maxVoltageScale)
        } else {
            1.0
        }

        // 3. Gen-5 drop-lock state machine for rapid multi-ball recovery.
        if (abs(rawErrorRpm) <= dropArmRpm) {
            dropArmed = true
        }
        if (mode == Mode.DROP_LOCK) {
            dropLockElapsed += dt
            if (rawErrorRpm <= dropReleaseRpm || dropLockElapsed >= dropMaxHoldSeconds) {
                mode = Mode.HOLD
                dropLockElapsed = 0.0
            } else {
                return 1.0
            }
        } else if (dropArmed && rawErrorRpm >= dropTriggerRpm) {
            mode = Mode.DROP_LOCK
            dropArmed = false
            dropLockElapsed = 0.0
            return 1.0
        }

        // 4. Bang-bang full power during large spin-up deficits; pure coast on large overspeed (12649 / 12808).
        if (rawErrorRpm >= bangBangThresholdRpm) {
            mode = Mode.SPINUP
            return 1.0
        }
        if (rawErrorRpm <= -bangBangThresholdRpm) {
            mode = Mode.COAST
            return 0.0
        }

        // 5. Steady-state voltage-compensated feedforward + proportional + conditional anti-windup integral.
        mode = Mode.HOLD
        val filteredErrorTps = targetTps - filteredVelocityTps
        val ff = lastVoltageScale * (kS + kV * targetTps)
        val pTerm = kP * filteredErrorTps

        val iTerm = if (kI > 0.0) {
            if (!offBand) {
                val maxIntegral = maxIntegralOutput / kI
                integral = (integral + filteredErrorTps * dt).coerceIn(-maxIntegral, maxIntegral)
            }
            kI * integral
        } else {
            0.0
        }

        // Anti-plugging clamp: coast down instead of actively reversing the flywheel motors.
        return (ff + pTerm + iTerm).coerceIn(0.0, 1.0)
    }

    fun rpmToTps(rpm: Double): Double = rpm * ticksPerRev / 60.0
    fun tpsToRpm(tps: Double): Double = tps * 60.0 / ticksPerRev

    private fun updateVoltageFilters(batteryVolts: Double, dt: Double, freezeSlow: Boolean) {
        if (!batteryVolts.isFinite() || batteryVolts < 6.0 || batteryVolts > 18.0) return
        if (!hasVoltageSample) {
            busVoltageSlow = batteryVolts
            busVoltageFast = batteryVolts
            hasVoltageSample = true
            return
        }
        val alphaFast = dt / (tauBusFastSeconds + dt)
        busVoltageFast += alphaFast * (batteryVolts - busVoltageFast)
        if (!freezeSlow) {
            val alphaSlow = dt / (tauBusSlowSeconds + dt)
            busVoltageSlow += alphaSlow * (batteryVolts - busVoltageSlow)
        }
    }
}
