package com.vi.slam.android.camera

import android.util.Size

/**
 * Camera configuration parameters
 */
data class CameraConfig(
    val resolution: Size,
    val fps: Int,
    val format: ImageFormat,
    val exposureMode: ExposureMode
)

/**
 * Supported image formats
 */
enum class ImageFormat {
    YUV_420_888,
    JPEG
}

/**
 * Exposure control modes
 */
enum class ExposureMode {
    AUTO,
    MANUAL,
    CONTINUOUS
}

/**
 * Camera hardware capability levels
 */
enum class HardwareLevel {
    LEGACY,
    LIMITED,
    FULL,
    LEVEL_3,
    EXTERNAL
}

data class CameraInfo(
    val timestampSource: String = "UNKNOWN",
    val hardwareLevel: String = "UNKNOWN",
    val antibanding60Hz: Boolean = false,
    val exposurePriority: Boolean = false
)

/** Camera2 sensor times. A missing exposure or skew stays unknown in the recording. */
data class FrameTiming(val startNs: Long, val exposureNs: Long?, val rollingSkewNs: Long?) {
    val midNs: Long? get() = exposureNs?.let { startNs + it / 2 }

    companion object {
        const val MAX_EXPOSURE_NS = 16_600_000L
    }
}
