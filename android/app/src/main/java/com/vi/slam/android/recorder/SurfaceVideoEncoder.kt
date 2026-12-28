package com.vi.slam.android.recorder

import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaCodecList
import android.media.MediaFormat
import android.media.MediaMuxer
import android.os.Build
import android.os.SystemClock
import android.view.Surface
import java.io.File
import java.util.concurrent.FutureTask
import java.util.concurrent.TimeUnit

internal interface VideoOutput {
    val surface: Surface
    val name: String
    val hardwareAccelerated: Boolean?
    fun finish(): List<Long>
}

/** Drain continuously so Camera2 never waits for the caller to fetch an encoded frame. */
internal class SurfaceVideoEncoder(file: File, config: RecorderConfig) : VideoOutput {
    private val codec: MediaCodec
    private val muxer: MediaMuxer
    override val surface: Surface
    override val name: String
    override val hardwareAccelerated: Boolean?
    @Volatile private var stopping = false
    private val output = FutureTask { drain() }

    init {
        val mime = MediaFormat.MIMETYPE_VIDEO_AVC
        val format = MediaFormat.createVideoFormat(mime, config.videoWidth, config.videoHeight).apply {
            setInteger(MediaFormat.KEY_COLOR_FORMAT, MediaCodecInfo.CodecCapabilities.COLOR_FormatSurface)
            setInteger(MediaFormat.KEY_FRAME_RATE, config.videoFps)
            setInteger(MediaFormat.KEY_BIT_RATE, config.videoBitrate)
            setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, 1)
            // AVC Baseline also excludes B frames on API 26-28.
            setInteger(MediaFormat.KEY_PROFILE, MediaCodecInfo.CodecProfileLevel.AVCProfileBaseline)
            if (Build.VERSION.SDK_INT >= 29) setInteger(MediaFormat.KEY_MAX_B_FRAMES, 0)
        }
        val codecs = MediaCodecList(MediaCodecList.REGULAR_CODECS)
        val hardware = if (Build.VERSION.SDK_INT >= 29) {
            codecs.codecInfos.firstOrNull {
                it.isEncoder && it.isHardwareAccelerated && mime in it.supportedTypes &&
                    it.getCapabilitiesForType(mime).isFormatSupported(format)
            }
        } else null
        // Some devices under-report the supported bitrate. Let the platform encoder validate
        // the same 18 Mbps format at configure time and record the actual implementation.
        codec = if (hardware != null) MediaCodec.createByCodecName(hardware.name)
            else MediaCodec.createEncoderByType(mime)
        name = codec.name
        try {
            hardwareAccelerated = if (Build.VERSION.SDK_INT >= 29) codec.codecInfo.isHardwareAccelerated else null
            val modes = codec.codecInfo.getCapabilitiesForType(mime).encoderCapabilities
            if (modes.isBitrateModeSupported(MediaCodecInfo.EncoderCapabilities.BITRATE_MODE_CBR)) {
                format.setInteger(MediaFormat.KEY_BITRATE_MODE, MediaCodecInfo.EncoderCapabilities.BITRATE_MODE_CBR)
            }
            codec.configure(format, null, null, MediaCodec.CONFIGURE_FLAG_ENCODE)
            surface = codec.createInputSurface()
            try {
                codec.start()
                muxer = MediaMuxer(file.path, MediaMuxer.OutputFormat.MUXER_OUTPUT_MPEG_4)
            } catch (e: Exception) {
                surface.release()
                throw e
            }
        } catch (e: Exception) {
            codec.release()
            throw e
        }
        Thread(output, "AVC writer").start()
    }

    override fun finish(): List<Long> {
        stopping = true
        return output.get(10, TimeUnit.SECONDS)
    }

    private fun drain(): List<Long> {
        val timesUs = mutableListOf<Long>()
        val info = MediaCodec.BufferInfo()
        var track = -1
        var deadlineMs = Long.MAX_VALUE
        try {
            while (true) {
                if (stopping && deadlineMs == Long.MAX_VALUE) {
                    codec.signalEndOfInputStream()
                    deadlineMs = SystemClock.elapsedRealtime() + 5_000
                }
                check(SystemClock.elapsedRealtime() < deadlineMs) { "AVC encoder timed out at EOS" }
                val index = codec.dequeueOutputBuffer(info, 10_000L)
                if (index == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED) {
                    check(track == -1) { "AVC output format changed mid-recording" }
                    track = muxer.addTrack(codec.outputFormat)
                    muxer.start()
                } else if (index >= 0) {
                    try {
                        if (info.size > 0 && info.flags and MediaCodec.BUFFER_FLAG_CODEC_CONFIG == 0) {
                            check(track >= 0)
                            check(timesUs.isEmpty() || timesUs.last() < info.presentationTimeUs) {
                                "Non-monotonic video presentation time"
                            }
                            val buffer = checkNotNull(codec.getOutputBuffer(index))
                            muxer.writeSampleData(track, buffer, info)
                            timesUs.add(info.presentationTimeUs)
                        }
                    } finally {
                        codec.releaseOutputBuffer(index, false)
                    }
                    if (info.flags and MediaCodec.BUFFER_FLAG_END_OF_STREAM != 0) break
                }
            }
            check(timesUs.isNotEmpty()) { "Recording contains no video samples" }
            muxer.stop()
            return timesUs
        } finally {
            try {
                muxer.release()
            } finally {
                surface.release()
                codec.release()
            }
        }
    }
}
