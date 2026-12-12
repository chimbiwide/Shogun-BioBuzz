package org.firstinspires.ftc.teamcode.ml

import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.Locale
import kotlin.math.PI
import kotlin.math.exp
import kotlin.math.sqrt
import kotlin.math.tanh

/**
 * Pure Kotlin Multi-Layer Perceptron (MLP) forward pass for on-robot inference.
 *
 * Uses pre-allocated scratch buffers so repeated calls inside a 50–100 Hz FTC loop do not allocate.
 * Weight matrices use PyTorch's `[out_features][in_features]` layout:
 *   `z[i] = bias[i] + sum_j(weights[i][j] * x[j])`
 */
class Mlp(
    val layers: List<Layer>,
    val inputScaler: Scaler? = null,
    val outputScaler: Scaler? = null,
) {
    enum class Activation {
        LINEAR,
        RELU,
        LEAKY_RELU,
        TANH,
        SIGMOID,
        SILU,
        GELU;

        fun apply(x: Double): Double = when (this) {
            LINEAR -> x
            RELU -> if (x > 0.0) x else 0.0
            LEAKY_RELU -> if (x > 0.0) x else 0.01 * x
            TANH -> tanh(x)
            SIGMOID -> 1.0 / (1.0 + exp(-x))
            SILU -> x / (1.0 + exp(-x))
            GELU -> 0.5 * x * (1.0 + tanh(SQRT_2_OVER_PI * (x + 0.044715 * x * x * x)))
        }

        companion object {
            private val SQRT_2_OVER_PI = sqrt(2.0 / PI)

            fun parse(name: String): Activation = when (name.trim().uppercase(Locale.US)) {
                "LINEAR", "IDENTITY", "NONE" -> LINEAR
                "RELU" -> RELU
                "LEAKY_RELU", "LEAKYRELU" -> LEAKY_RELU
                "TANH" -> TANH
                "SIGMOID" -> SIGMOID
                "SILU", "SWISH" -> SILU
                "GELU" -> GELU
                else -> throw IllegalArgumentException("Unknown activation: $name")
            }
        }
    }

    /** Optional standardization: `(x - mean) / std` on inputs, `y * std + mean` on outputs. */
    class Scaler(
        val mean: DoubleArray,
        val std: DoubleArray,
    ) {
        val size: Int = mean.size

        init {
            require(mean.isNotEmpty()) { "Scaler mean cannot be empty" }
            require(mean.size == std.size) {
                "Scaler mean (${mean.size}) and std (${std.size}) must have the same length"
            }
        }

        fun normalizeInto(src: DoubleArray, dst: DoubleArray) {
            for (i in 0 until size) {
                val s = std[i]
                dst[i] = if (s != 0.0) (src[i] - mean[i]) / s else src[i] - mean[i]
            }
        }

        fun denormalizeInPlace(values: DoubleArray, length: Int = size) {
            for (i in 0 until length) {
                values[i] = values[i] * std[i] + mean[i]
            }
        }
    }

    /** One dense layer: `y = activation(W * x + b)`, with `weights` shaped `[outSize][inSize]`. */
    class Layer(
        val weights: Array<DoubleArray>,
        val bias: DoubleArray,
        val activation: Activation = Activation.TANH,
    ) {
        val outSize: Int = weights.size
        val inSize: Int

        init {
            require(outSize > 0) { "Layer weights cannot be empty" }
            require(bias.size == outSize) {
                "Layer bias (${bias.size}) must match weights rows ($outSize)"
            }
            inSize = weights[0].size
            require(inSize > 0) { "Layer input size must be > 0" }
            for (row in 1 until outSize) {
                require(weights[row].size == inSize) {
                    "Layer weight row $row has length ${weights[row].size}, expected $inSize"
                }
            }
        }

        fun forwardInto(input: DoubleArray, output: DoubleArray) {
            for (i in 0 until outSize) {
                val row = weights[i]
                var sum = bias[i]
                for (j in 0 until inSize) {
                    sum += row[j] * input[j]
                }
                output[i] = activation.apply(sum)
            }
        }
    }

    val inputSize: Int
    val outputSize: Int

    // Pre-allocated ping-pong buffers so forward() does zero heap allocations.
    private val bufA: DoubleArray
    private val bufB: DoubleArray

    init {
        require(layers.isNotEmpty()) { "MLP must have at least one layer" }
        inputSize = layers.first().inSize
        outputSize = layers.last().outSize

        for (i in 1 until layers.size) {
            val prev = layers[i - 1]
            val curr = layers[i]
            require(curr.inSize == prev.outSize) {
                "Layer $i expects ${curr.inSize} inputs, but layer ${i - 1} outputs ${prev.outSize}"
            }
        }
        if (inputScaler != null) {
            require(inputScaler.size == inputSize) {
                "Input scaler size (${inputScaler.size}) must match inputSize ($inputSize)"
            }
        }
        if (outputScaler != null) {
            require(outputScaler.size == outputSize) {
                "Output scaler size (${outputScaler.size}) must match outputSize ($outputSize)"
            }
        }

        var maxWidth = inputSize
        for (layer in layers) {
            if (layer.outSize > maxWidth) maxWidth = layer.outSize
        }
        bufA = DoubleArray(maxWidth)
        bufB = DoubleArray(maxWidth)
    }

    /**
     * Zero-allocation forward pass: reads [input] (size [inputSize]) and writes results into [output]
     * (size >= [outputSize]), returning [output].
     */
    fun forward(input: DoubleArray, output: DoubleArray): DoubleArray {
        require(input.size == inputSize) { "Expected $inputSize inputs, got ${input.size}" }
        require(output.size >= outputSize) { "Output buffer size (${output.size}) < outputSize ($outputSize)" }

        var src = bufA
        var dst = bufB

        if (inputScaler != null) {
            inputScaler.normalizeInto(input, src)
        } else {
            System.arraycopy(input, 0, src, 0, inputSize)
        }

        for (i in layers.indices) {
            layers[i].forwardInto(src, dst)
            val tmp = src
            src = dst
            dst = tmp
        }

        if (outputScaler != null) {
            outputScaler.denormalizeInPlace(src, outputSize)
        }

        System.arraycopy(src, 0, output, 0, outputSize)
        return output
    }

    /** Convenience forward pass, e.g. `mlp.predict(distanceIn, offAxisDeg)` or `mlp.predict(*array)`. */
    fun predict(vararg input: Double): DoubleArray {
        return forward(input, DoubleArray(outputSize))
    }

    companion object {
        /**
         * Loads an MLP from the `model_weights.json` format exported by `../shot-model/train.py`:
         * - `normalization.{x_mean, x_std, y_mean, y_std}` (or optional top-level `input_mean`/`input_std`/`output_mean`/`output_std`)
         * - `layers[i].{weights, bias, activation}`
         */
        fun fromJson(json: String): Mlp = fromJsonObject(JSONObject(json))

        fun fromJsonObject(root: JSONObject): Mlp {
            val norm = root.optJSONObject("normalization")
            val inputScaler = if (norm != null) {
                parseScaler(norm, "x_mean", "x_std")
            } else {
                parseScaler(root, "input_mean", "input_std")
            }
            val outputScaler = if (norm != null) {
                parseScaler(norm, "y_mean", "y_std")
            } else {
                parseScaler(root, "output_mean", "output_std")
            }

            val hiddenDefault = root.optString("hidden_activation", "tanh")
            val outputDefault = root.optString("output_activation", "linear")

            val layersJson = root.getJSONArray("layers")
            val layers = ArrayList<Layer>(layersJson.length())
            for (i in 0 until layersJson.length()) {
                val obj = layersJson.getJSONObject(i)
                val weights = parseMatrix(obj.getJSONArray("weights"))
                val biasKey = if (obj.has("bias")) "bias" else "biases"
                val bias = parseVector(obj.getJSONArray(biasKey))
                val defaultActivation = if (i == layersJson.length() - 1) outputDefault else hiddenDefault
                val activation = Activation.parse(obj.optString("activation", defaultActivation))
                layers.add(Layer(weights, bias, activation))
            }

            return Mlp(layers, inputScaler, outputScaler)
        }

        /** Loads an MLP from a JSON file on disk (e.g., `/sdcard/FIRST/data/model_weights.json`). */
        fun fromFile(file: File): Mlp = fromJson(file.readText())

        private fun parseScaler(obj: JSONObject, meanKey: String, stdKey: String): Scaler? {
            if (!obj.has(meanKey) && !obj.has(stdKey)) return null
            return Scaler(
                mean = parseVector(obj.getJSONArray(meanKey)),
                std = parseVector(obj.getJSONArray(stdKey)),
            )
        }

        private fun parseVector(array: JSONArray): DoubleArray {
            return DoubleArray(array.length()) { i -> array.getDouble(i) }
        }

        private fun parseMatrix(array: JSONArray): Array<DoubleArray> {
            return Array(array.length()) { r -> parseVector(array.getJSONArray(r)) }
        }
    }
}
