package com.vi.slam.android.camera

import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CaptureRequest
import android.util.Range
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.mockito.kotlin.*
import org.robolectric.RobolectricTestRunner
import org.robolectric.shadow.api.Shadow
import org.robolectric.annotation.Config

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class ParkingCapturePolicyTest {
    @Test
    fun prefersFixedThirtyFpsAndOnlyUsesSupportedFallbacks() {
        val variable = Range(15, 30)
        val fixed = Range(30, 30)
        assertEquals(fixed, selectFps(arrayOf(variable, fixed), 30))
        assertEquals(variable, selectFps(arrayOf(variable), 30))
        assertNull(selectFps(arrayOf(Range(15, 24)), 30))
    }

    @Test
    fun fixedFocusLimitedCameraKeepsAeAndDoesNotForceAShutter() {
        val info = mock<CameraCharacteristics>()
        whenever(info[CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES]).thenReturn(intArrayOf(CaptureRequest.CONTROL_AF_MODE_OFF))
        whenever(info[CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES]).thenReturn(arrayOf(Range(15, 30)))
        val policy = ParkingCapturePolicy(info, HardwareLevel.LIMITED)
        val request = Shadow.newInstanceOf(CaptureRequest.Builder::class.java)
        assertFalse(policy.configure(request, 30))
        assertFalse(policy.info.exposurePriority)
        assertFalse(policy.info.antibanding60Hz)
        assertEquals(CaptureRequest.CONTROL_AE_MODE_ON, request[CaptureRequest.CONTROL_AE_MODE])
        assertEquals(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF, request[CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE])
        assertEquals(CaptureRequest.CONTROL_AF_MODE_OFF, request[CaptureRequest.CONTROL_AF_MODE])
        assertNull(request[CaptureRequest.SENSOR_EXPOSURE_TIME])
    }

    @Test
    fun requestsOneShotAfAndSixtyHzWhenAvailable() {
        val info = mock<CameraCharacteristics>()
        whenever(info[CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES]).thenReturn(intArrayOf(CaptureRequest.CONTROL_AF_MODE_AUTO))
        whenever(info[CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES]).thenReturn(arrayOf(Range(30, 30)))
        whenever(info[CameraCharacteristics.CONTROL_AE_AVAILABLE_ANTIBANDING_MODES])
            .thenReturn(intArrayOf(CaptureRequest.CONTROL_AE_ANTIBANDING_MODE_60HZ))
        whenever(info.availableCaptureRequestKeys).thenReturn(listOf(CaptureRequest.CONTROL_AF_TRIGGER))
        val policy = ParkingCapturePolicy(info, HardwareLevel.FULL)
        val request = Shadow.newInstanceOf(CaptureRequest.Builder::class.java)
        assertTrue(policy.configure(request, 30))
        assertEquals(CaptureRequest.CONTROL_AF_MODE_AUTO, request[CaptureRequest.CONTROL_AF_MODE])
        assertEquals(CaptureRequest.CONTROL_AE_ANTIBANDING_MODE_60HZ, request[CaptureRequest.CONTROL_AE_ANTIBANDING_MODE])
    }

    @Test
    fun limitsOnlyLongExposuresAndReleasesInBrightLight() {
        assertFalse(shouldLimitExposure(false, 3_000_000, 100, 50))
        assertFalse(shouldLimitExposure(false, 16_600_000, 100, 50))
        assertTrue(shouldLimitExposure(false, 16_600_001, 100, 50))
        assertTrue(shouldLimitExposure(true, 16_600_000, 100, 50))
        assertFalse(shouldLimitExposure(true, 16_600_000, 50, 50))
    }
}
