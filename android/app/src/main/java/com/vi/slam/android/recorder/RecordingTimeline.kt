package com.vi.slam.android.recorder

import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.sensor.IMUSample
import com.vi.slam.android.sensor.SensorType
import java.io.BufferedWriter
import java.io.Closeable
import java.io.File
import java.util.PriorityQueue
import kotlin.math.abs
import kotlin.math.roundToLong

/** Preserve simultaneous gyro and accel events while rejecting repeats of the same sensor. */
internal class ImuWriter(private val sink: BufferedWriter) : Closeable {
    private val pending = PriorityQueue(compareBy<IMUSample>({ it.timestampNs }, { it.type }))
    private var newestNs = 0L
    private var last: IMUSample? = null
    var count = 0L
        private set
    var rejected = 0L
        private set

    init {
        sink.write("timestamp_ns,sensor_type,x,y,z\n")
    }

    fun add(sample: IMUSample) {
        newestNs = maxOf(newestNs, sample.timestampNs)
        pending.add(sample)
        // Separate sensor FIFOs can deliver interleaved batches. Limit both memory and write lag.
        while (pending.element().timestampNs < newestNs - 250_000_000L || pending.size > 2048) {
            emit(pending.remove())
        }
    }

    private fun emit(sample: IMUSample) {
        val previous = last
        if (previous != null && (sample.timestampNs < previous.timestampNs ||
                (sample.timestampNs == previous.timestampNs && sample.type <= previous.type))) {
            rejected++
            return
        }
        val type = if (sample.type == SensorType.ACCELEROMETER) "accel" else "gyro"
        sink.write("${sample.timestampNs},$type,${sample.x},${sample.y},${sample.z}\n")
        last = sample
        count++
    }

    override fun close() {
        sink.use {
            while (pending.isNotEmpty()) emit(pending.remove())
        }
    }
}

/** MediaCodec timestamps are in microseconds. Never shift subsequent rows after an encoder drop. */
internal fun matchFrames(
    captures: List<FrameTiming>,
    timesUs: List<Long>,
    sensorMinusVideoNs: Long
): List<FrameTiming> {
    check(timesUs.isNotEmpty()) { "No encoded frames" }
    var position = 0
    return timesUs.map { pts ->
        val timestamp = pts * 1000 + sensorMinusVideoNs
        while (position < captures.size && captures[position].startNs < timestamp - 2_000_000L) position++
        val frame = captures.getOrNull(position++)
        check(frame != null && abs(frame.startNs - timestamp) <= 2_000_000L) {
            "No capture result for video PTS $pts us (expected $timestamp ns)"
        }
        frame
    }
}

internal fun writeFrames(file: File, frames: List<FrameTiming>) {
    file.bufferedWriter().use { writer ->
        writer.write("frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns\n")
        frames.forEachIndexed { index, frame ->
            // An empty field indicates unavailable sensor metadata, never an invented duration.
            writer.write("$index,${frame.startNs},${frame.midNs ?: ""},")
            writer.write("${frame.exposureNs ?: ""},${frame.rollingSkewNs ?: ""}\n")
        }
    }
}

internal fun estimateDrops(frames: List<FrameTiming>, fps: Int): Long =
    frames.zipWithNext { a, b ->
        ((b.startNs - a.startNs) * fps / 1e9).roundToLong().minus(1).coerceAtLeast(0)
    }.sum()
