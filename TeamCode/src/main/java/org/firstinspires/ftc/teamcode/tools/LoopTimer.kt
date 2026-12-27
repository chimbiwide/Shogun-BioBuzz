package org.firstinspires.ftc.teamcode.tools

/**
 * Tracks smoothed loop period / frequency and throttles Driver Station telemetry updates
 * to reduce per-loop overhead during competition matches.
 */
class LoopTimer(
    private val telemetryIntervalSeconds: Double = 0.10,
    private val emaAlpha: Double = 0.15,
) {
    private var lastLoopNanos: Long = 0L
    private var hasLastLoop: Boolean = false
    private var lastTelemetryNanos: Long = 0L
    private var hasTelemetry: Boolean = false

    /** Exponentially smoothed loop time in milliseconds. */
    var loopMs: Double = 0.0
        private set

    /** Smoothed loop frequency in Hz (0 until the first interval is measured). */
    val loopHz: Double
        get() = if (loopMs > 1e-6) 1000.0 / loopMs else 0.0

    fun reset(nowNanos: Long = System.nanoTime()) {
        lastLoopNanos = nowNanos
        hasLastLoop = true
        lastTelemetryNanos = 0L
        hasTelemetry = false
        loopMs = 0.0
    }

    /**
     * Call once per loop. Returns clamped `dt` in seconds (`0.0..0.1`).
     */
    fun tick(nowNanos: Long = System.nanoTime()): Double {
        if (!hasLastLoop) {
            lastLoopNanos = nowNanos
            hasLastLoop = true
            return 0.02
        }
        val rawSeconds = (nowNanos - lastLoopNanos) / 1e9
        lastLoopNanos = nowNanos
        val rawMs = rawSeconds * 1000.0
        if (rawMs > 0.0 && rawMs < 500.0) {
            loopMs = if (loopMs == 0.0) rawMs else loopMs + emaAlpha * (rawMs - loopMs)
        }
        return rawSeconds.coerceIn(0.0, 0.1)
    }

    /** True when at least [telemetryIntervalSeconds] have elapsed since the last telemetry push. */
    fun shouldUpdateTelemetry(nowNanos: Long = System.nanoTime()): Boolean {
        if (telemetryIntervalSeconds <= 0.0) return true
        if (!hasTelemetry || (nowNanos - lastTelemetryNanos) >= telemetryIntervalSeconds * 1e9) {
            lastTelemetryNanos = nowNanos
            hasTelemetry = true
            return true
        }
        return false
    }
}
