package com.vi.slam.android.camera

import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.os.Build
import android.util.Range

internal fun selectFps(ranges: Array<out Range<Int>>, fps: Int): Range<Int>? =
    ranges.filter { it.upper == fps }.maxByOrNull { it.lower }

internal fun shouldLimitExposure(
    limited: Boolean, exposureNs: Long?, sensitivity: Int?, minSensitivity: Int
): Boolean {
    // Release the priority constraint in bright scenes so AE can shorten the shutter again.
    if (limited) return sensitivity != null && sensitivity > minSensitivity
    return exposureNs != null && exposureNs > FrameTiming.MAX_EXPOSURE_NS
}

/** A new policy is created for each Camera2 session. All requests keep AE on. */
internal class ParkingCapturePolicy(private val camera: CameraCharacteristics, level: HardwareLevel) {
    private val afModes = camera[CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES] ?: intArrayOf()
    private val focusMode = listOf(CaptureRequest.CONTROL_AF_MODE_AUTO,
        CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO,
        CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE).firstOrNull { it in afModes }
    private val antiBand = camera[CameraCharacteristics.CONTROL_AE_AVAILABLE_ANTIBANDING_MODES]
    private val priorityKey = exposurePriorityKey()
    private var limiting = false
    val info = CameraInfo(
        timestampSource = if (camera[CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE] ==
            CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME) "REALTIME" else "UNKNOWN",
        hardwareLevel = level.name,
        antibanding60Hz = antiBand?.contains(CaptureRequest.CONTROL_AE_ANTIBANDING_MODE_60HZ) == true,
        exposurePriority = priorityKey != null
    )

    fun configure(builder: CaptureRequest.Builder, fps: Int): Boolean {
        val range = selectFps(camera[CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES].orEmpty(), fps)
            ?: throw CameraException("Camera has no AE range ending at $fps fps")
        builder.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO)
        builder.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON)
        builder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, range)
        builder.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
        if (info.antibanding60Hz) {
            builder.set(CaptureRequest.CONTROL_AE_ANTIBANDING_MODE, CaptureRequest.CONTROL_AE_ANTIBANDING_MODE_60HZ)
        }
        if (focusMode != null) {
            builder.set(CaptureRequest.CONTROL_AF_MODE, focusMode)
            return CaptureRequest.CONTROL_AF_TRIGGER in camera.availableCaptureRequestKeys
        }
        if (CaptureRequest.CONTROL_AF_MODE_OFF in afModes) {
            builder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF)
        }
        return false
    }

    /** Change repeating requests only on a transition across the upper bound. */
    fun updateExposure(builder: CaptureRequest.Builder, result: CaptureResult): Boolean {
        val key = priorityKey ?: return false
        val minimum = camera[CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE]?.lower ?: return false
        val cap = shouldLimitExposure(limiting, result[CaptureResult.SENSOR_EXPOSURE_TIME],
            result[CaptureResult.SENSOR_SENSITIVITY], minimum)
        if (limiting == cap) return false
        limiting = cap
        builder.set(key, if (cap) EXPOSURE_TIME_PRIORITY else 0)
        builder.set(CaptureRequest.SENSOR_EXPOSURE_TIME, if (cap) FrameTiming.MAX_EXPOSURE_NS else null)
        return true
    }

    // These public Camera2 keys were added in API 36. Discover them by name on compile SDK 34.
    // Without priority support AE ignores SENSOR_EXPOSURE_TIME. Keep automatic exposure intact.
    @Suppress("UNCHECKED_CAST")
    private fun exposurePriorityKey(): CaptureRequest.Key<Int>? {
        if (Build.VERSION.SDK_INT < 36 ||
            camera[CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE]?.contains(FrameTiming.MAX_EXPOSURE_NS) != true ||
            camera[CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE] == null) return null
        val modes = camera.keys.firstOrNull { it.name == "android.control.aeAvailablePriorityModes" } ?: return null
        if (EXPOSURE_TIME_PRIORITY !in (camera[modes] as? IntArray ?: return null)) return null
        val keys = camera.availableCaptureRequestKeys
        if (CaptureRequest.SENSOR_EXPOSURE_TIME !in keys) return null
        return keys.firstOrNull { it.name == "android.control.aePriorityMode" } as? CaptureRequest.Key<Int>
    }

    companion object {
        private const val EXPOSURE_TIME_PRIORITY = 2
    }
}
