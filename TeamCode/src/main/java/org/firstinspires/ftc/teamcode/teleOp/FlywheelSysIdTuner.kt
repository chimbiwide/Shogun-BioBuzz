package org.firstinspires.ftc.teamcode.teleOp

import com.bylazar.telemetry.JoinedTelemetry
import com.bylazar.telemetry.PanelsTelemetry
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.RobotConstants
import org.firstinspires.ftc.teamcode.tools.Battery
import org.firstinspires.ftc.teamcode.tools.Flywheel
import org.firstinspires.ftc.teamcode.tools.FlywheelSysIdFitter
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Automatic flywheel system identification & step-response verification OpMode
 * (modeled on 12649 Code Blooded `FlywheelSysIdTuner` and BioHORS `FlywheelTunerCore`).
 *
 * Put the robot on blocks or open floor with NO pollen in the hopper, then:
 *   CROSS     -> Run automatic power sweep (0.20..0.80 in 0.10 steps) to fit FLYWHEEL_KS & FLYWHEEL_KV at 12 V.
 *   TRIANGLE  -> Run a 2000 RPM closed-loop step-response test (measures rise time, overshoot, and ripple).
 *   CIRCLE    -> Stop / abort and coast flywheel to 0.
 *
 * Copy the reported `FLYWHEEL_KS` and `FLYWHEEL_KV` directly into `RobotConstants.kt`.
 */
@TeleOp(name = "Flywheel SysId Tuner", group = "BioBuzz Tuning")
class FlywheelSysIdTuner : OpMode() {
    private enum class Mode { IDLE, SWEEP, STEP_TEST, DONE }

    private lateinit var hubs: List<LynxModule>
    private lateinit var battery: Battery
    private lateinit var flywheel: Flywheel

    private var mode = Mode.IDLE
    private val stepTimer = ElapsedTime()

    // Sweep state
    private val sweepPowers = listOf(0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80)
    private var sweepIndex = 0
    private var stableSeconds = 0.0
    private var lastSampleRpm = 0.0
    private var lastLoopNanos = 0L
    private val stepVelocitySamples = ArrayList<Double>()
    private val stepVoltageSamples = ArrayList<Double>()
    private val collectedSamples = ArrayList<FlywheelSysIdFitter.Sample>()
    private var fitResult: FlywheelSysIdFitter.FitResult? = null
    private var statusMessage = "Press CROSS for kS/kV sweep | TRIANGLE for 2000 RPM step test"

    // Step test state
    private var stepRiseSeconds: Double? = null
    private var stepMaxRpm = 0.0
    private var stepMinHoldRpm = Double.POSITIVE_INFINITY
    private var stepMaxHoldRpm = 0.0

    override fun init() {
        if (RobotConstants.USE_PANELS) {
            telemetry = JoinedTelemetry(PanelsTelemetry.ftcTelemetry, telemetry)
        }
        hubs = hardwareMap.getAll(LynxModule::class.java)
        for (hub in hubs) {
            hub.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL
        }
        battery = Battery(hardwareMap)
        flywheel = Flywheel(hardwareMap, battery = battery)
    }

    override fun init_loop() {
        telemetry.addLine("Flywheel SysId Tuner — keep hopper empty & hands clear!")
        telemetry.addData("Battery", "%.2f V".format(battery.readNow()))
        telemetry.addLine("CROSS: run kS/kV power sweep | TRIANGLE: 2000 RPM step test | CIRCLE: stop")
        telemetry.update()
    }

    override fun start() {
        lastLoopNanos = System.nanoTime()
    }

    override fun loop() {
        for (hub in hubs) {
            hub.clearBulkCache()
        }

        val now = System.nanoTime()
        val dt = ((now - lastLoopNanos) / 1e9).coerceIn(0.0, 0.1)
        lastLoopNanos = now

        if (gamepad1.circleWasPressed()) {
            abort("Stopped by driver.")
        } else if (gamepad1.crossWasPressed()) {
            startSweep()
        } else if (gamepad1.triangleWasPressed()) {
            startStepTest()
        }

        when (mode) {
            Mode.IDLE, Mode.DONE -> flywheel.stop()
            Mode.SWEEP -> updateSweep(dt)
            Mode.STEP_TEST -> updateStepTest()
        }

        showTelemetry()
    }

    override fun stop() {
        flywheel.stop()
    }

    private fun startSweep() {
        mode = Mode.SWEEP
        sweepIndex = 0
        collectedSamples.clear()
        fitResult = null
        beginSweepStep()
        statusMessage = "Sweeping power 0.20 -> 0.80..."
    }

    private fun beginSweepStep() {
        stepTimer.reset()
        stableSeconds = 0.0
        lastSampleRpm = flywheel.currentRpm()
        stepVelocitySamples.clear()
        stepVoltageSamples.clear()
    }

    private fun updateSweep(dt: Double) {
        val power = sweepPowers[sweepIndex]
        flywheel.setPower(power)
        battery.update()

        val rpm = flywheel.currentRpm()
        val tps = flywheel.currentVelocityTps()
        val elapsed = stepTimer.seconds()

        if (elapsed >= MIN_STEP_SECONDS) {
            if (abs(rpm - lastSampleRpm) <= STABLE_DELTA_RPM) {
                stableSeconds += dt
                stepVelocitySamples.add(tps)
                val v = battery.volts
                if (v.isFinite() && v > 6.0) stepVoltageSamples.add(v)
            } else {
                stableSeconds = 0.0
                stepVelocitySamples.clear()
                stepVoltageSamples.clear()
            }
        }
        lastSampleRpm = rpm

        val settled = stableSeconds >= STABLE_HOLD_SECONDS && stepVelocitySamples.size >= MIN_SAMPLES
        val timedOut = elapsed >= MAX_STEP_SECONDS
        if (settled || timedOut) {
            val avgTps = if (stepVelocitySamples.isNotEmpty()) stepVelocitySamples.average() else tps
            val avgVolts = if (stepVoltageSamples.isNotEmpty()) stepVoltageSamples.average() else battery.readNow()
            collectedSamples.add(FlywheelSysIdFitter.Sample(power, avgVolts, avgTps))

            sweepIndex += 1
            if (sweepIndex >= sweepPowers.size) {
                flywheel.stop()
                fitResult = FlywheelSysIdFitter.fit(collectedSamples, RobotConstants.FLYWHEEL_NOMINAL_VOLTAGE)
                mode = Mode.DONE
                statusMessage = if (fitResult != null) {
                    "SysId complete! Copy FLYWHEEL_KS and FLYWHEEL_KV into RobotConstants.kt"
                } else {
                    "SysId failed — check flywheel encoder wiring."
                }
            } else {
                beginSweepStep()
            }
        }
    }

    private fun startStepTest() {
        mode = Mode.STEP_TEST
        stepTimer.reset()
        stepRiseSeconds = null
        stepMaxRpm = 0.0
        stepMinHoldRpm = Double.POSITIVE_INFINITY
        stepMaxHoldRpm = 0.0
        statusMessage = "Running %.0f RPM closed-loop step test (%.1f s)...".format(STEP_TEST_RPM, STEP_TEST_DURATION_S)
    }

    private fun updateStepTest() {
        flywheel.setRpm(STEP_TEST_RPM)
        val elapsed = stepTimer.seconds()
        val rpm = flywheel.currentRpm()
        stepMaxRpm = max(stepMaxRpm, rpm)

        if (stepRiseSeconds == null && abs(rpm - STEP_TEST_RPM) <= RobotConstants.FLYWHEEL_RPM_TOLERANCE) {
            stepRiseSeconds = elapsed
        }
        if (elapsed >= 1.5) {
            stepMinHoldRpm = min(stepMinHoldRpm, rpm)
            stepMaxHoldRpm = max(stepMaxHoldRpm, rpm)
        }
        if (elapsed >= STEP_TEST_DURATION_S) {
            flywheel.stop()
            mode = Mode.DONE
            val riseStr = stepRiseSeconds?.let { "%.2f s".format(it) } ?: "DID NOT REACH"
            val overshoot = (stepMaxRpm - STEP_TEST_RPM).coerceAtLeast(0.0)
            val ripple = if (stepMinHoldRpm.isFinite()) stepMaxHoldRpm - stepMinHoldRpm else 0.0
            statusMessage = "Step %.0f RPM: rise=%s | overshoot=%.0f rpm | ripple=%.0f rpm".format(
                STEP_TEST_RPM, riseStr, overshoot, ripple
            )
        }
    }

    private fun abort(reason: String) {
        flywheel.stop()
        mode = Mode.IDLE
        statusMessage = reason
    }

    private fun showTelemetry() {
        telemetry.addData("Mode", mode)
        telemetry.addData("Status", statusMessage)
        telemetry.addData(
            "Flywheel",
            "%.0f rpm (filt %.0f) | pwr %.3f | %s | vScale %.2f".format(
                flywheel.currentRpm(),
                flywheel.filteredRpm(),
                flywheel.power,
                flywheel.mode,
                flywheel.voltageScale,
            )
        )
        telemetry.addData(
            "Encoders",
            "m1=%.0f tps | m2=%.0f tps | backup=%s | fight=%s".format(
                flywheel.motor1.velocity,
                flywheel.motor2.velocity,
                flywheel.usingBackupEncoder,
                flywheel.secondMotorFault,
            )
        )
        telemetry.addData("Battery", "%.2f V".format(battery.volts))

        if (mode == Mode.SWEEP) {
            telemetry.addData(
                "Sweep Step",
                "%d / %d (power %.2f, t=%.1fs)".format(
                    sweepIndex + 1, sweepPowers.size, sweepPowers[sweepIndex], stepTimer.seconds()
                )
            )
        }

        val fit = fitResult
        if (fit != null) {
            val maxRpm = flywheel.controller.tpsToRpm(fit.maxTpsAtNominalV)
            telemetry.addLine("--- Paste into RobotConstants.kt ---")
            telemetry.addLine("const val FLYWHEEL_KS = %.5f".format(fit.kS))
            telemetry.addLine("const val FLYWHEEL_KV = %.7f".format(fit.kV))
            telemetry.addData("Fit Quality", "R^2 = %.4f (%d pts) | max @ 12V = %.0f RPM".format(fit.rSquared, fit.sampleCount, maxRpm))
        }
        telemetry.update()
    }

    companion object {
        private const val MIN_STEP_SECONDS = 1.5
        private const val MAX_STEP_SECONDS = 4.0
        private const val STABLE_HOLD_SECONDS = 0.30
        private const val STABLE_DELTA_RPM = 45.0
        private const val MIN_SAMPLES = 10
        private const val STEP_TEST_RPM = 2000.0
        private const val STEP_TEST_DURATION_S = 3.5
    }
}
