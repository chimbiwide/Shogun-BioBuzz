package org.firstinspires.ftc.teamcode.tools

/**
 * Ordinary Least Squares (OLS) linear regression for flywheel system identification
 * (modeled on 12649 Code Blooded `FlywheelSysIdTuner` and BioHORS `FlywheelTunerCore`).
 *
 * Fits `u12 = kS + kV * velocityTps`, where `u12 = appliedPower * (batteryVolts / nominalVoltage)`
 * normalizes every steady-state bench sample to 12.0 V.
 */
object FlywheelSysIdFitter {
    data class Sample(
        val appliedPower: Double,
        val batteryVolts: Double,
        val velocityTps: Double,
    )

    data class FitResult(
        val kS: Double,
        val kV: Double,
        val rSquared: Double,
        val maxTpsAtNominalV: Double,
        val sampleCount: Int,
    )

    fun fit(samples: List<Sample>, nominalVoltage: Double = 12.0): FitResult? {
        val valid = samples.filter {
            it.appliedPower > 0.0 &&
                it.batteryVolts.isFinite() && it.batteryVolts > 6.0 &&
                it.velocityTps.isFinite() && it.velocityTps > 10.0
        }
        if (valid.size < 2) return null

        val xs = valid.map { it.velocityTps }
        val ys = valid.map { it.appliedPower * (it.batteryVolts / nominalVoltage) }

        val n = valid.size.toDouble()
        val meanX = xs.sum() / n
        val meanY = ys.sum() / n

        var sxx = 0.0
        var sxy = 0.0
        var syy = 0.0
        for (i in valid.indices) {
            val dx = xs[i] - meanX
            val dy = ys[i] - meanY
            sxx += dx * dx
            sxy += dx * dy
            syy += dy * dy
        }
        if (sxx <= 1e-12) return null

        val kV = sxy / sxx
        val kS = meanY - kV * meanX
        if (kV <= 0.0) return null

        var ssRes = 0.0
        for (i in valid.indices) {
            val pred = kS + kV * xs[i]
            val err = ys[i] - pred
            ssRes += err * err
        }
        val rSquared = if (syy > 1e-12) (1.0 - ssRes / syy).coerceIn(0.0, 1.0) else 1.0
        val maxTps = ((1.0 - kS) / kV).coerceAtLeast(0.0)

        return FitResult(
            kS = kS.coerceAtLeast(0.0),
            kV = kV,
            rSquared = rSquared,
            maxTpsAtNominalV = maxTps,
            sampleCount = valid.size,
        )
    }
}
