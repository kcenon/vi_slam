package com.vi.slam.android.ui

import android.app.Application
import android.media.Image
import com.vi.slam.android.calibration.CalibrationCapture
import com.vi.slam.android.calibration.CameraModelType
import com.vi.slam.android.calibration.CoverageMap
import com.vi.slam.android.calibration.IntrinsicCalibResult
import com.vi.slam.android.calibration.IntrinsicCalibrator
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.*
import org.junit.After
import org.junit.Assert.*
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import org.mockito.kotlin.*
import org.yaml.snakeyaml.Yaml
import java.nio.ByteBuffer

@OptIn(ExperimentalCoroutinesApi::class)
class CalibrationViewModelTest {
    @get:Rule val dir = TemporaryFolder()
    private val dispatcher = StandardTestDispatcher()
    private val calibrator = mock<IntrinsicCalibrator>()
    private val image = mock<Image>()
    private lateinit var viewModel: CalibrationViewModel

    @Before
    fun setup() {
        Dispatchers.setMain(dispatcher)
        val app = mock<Application>()
        whenever(app.filesDir).thenReturn(dir.root)
        whenever(calibrator.startIntrinsicCalibration(any())).thenReturn(Result.success(Unit))
        whenever(calibrator.getCoverageMap()).thenReturn(CoverageMap(Array(9) { it == 1 }))
        val plane = mock<Image.Plane>()
        whenever(image.width).thenReturn(1280)
        whenever(image.height).thenReturn(720)
        whenever(image.planes).thenReturn(arrayOf(plane))
        whenever(plane.rowStride).thenReturn(1280)
        whenever(plane.pixelStride).thenReturn(1)
        whenever(plane.buffer).thenReturn(ByteBuffer.allocate(1280 * 720))
        viewModel = CalibrationViewModel(app, calibrator, dispatcher)
    }

    @After
    fun tearDown() {
        Dispatchers.resetMain()
    }

    private fun detect(found: Boolean) {
        whenever(calibrator.captureCalibrationImage(any(), eq(1280), eq(720))).thenReturn(
            Result.success(CalibrationCapture(1, 1, byteArrayOf(), 1280, 720, found))
        )
    }

    private fun capture() {
        viewModel.captureCheckerboard()
        viewModel.onFrame(image, 1)
        dispatcher.scheduler.runCurrent()
    }

    @Test
    fun ignoresUnrequestedFramesAndMisses() {
        viewModel.onFrame(image, 1)
        verify(calibrator, never()).captureCalibrationImage(any(), any(), any())
        detect(false)
        capture()
        assertEquals(0, viewModel.uiState.value.checkerboardCaptureCount)
        assertTrue(viewModel.uiState.value.message!!.contains("not detected"))
        detect(true)
        capture()
        assertEquals(1, viewModel.uiState.value.checkerboardCaptureCount)
        assertEquals(1, viewModel.uiState.value.coveredRegions)
        viewModel.restart()
        assertEquals(0, viewModel.uiState.value.checkerboardCaptureCount)
    }

    @Test
    fun timeoutDoesNotAdvanceProgress() = runTest {
        viewModel.captureCheckerboard()
        advanceUntilIdle()
        assertFalse(viewModel.uiState.value.isProcessing)
        assertEquals(0, viewModel.uiState.value.checkerboardCaptureCount)
        assertNotNull(viewModel.uiState.value.message)
    }

    @Test
    fun rejectsInvalidHeight() {
        for (value in listOf("", "0", "-2", "NaN", "Infinity", "test")) {
            viewModel.updateHeight(value)
            assertNull(viewModel.uiState.value.heightMeters)
        }
        viewModel.updateHeight("1.43")
        assertEquals(1.43, viewModel.uiState.value.heightMeters)
    }

    @Test
    fun exportsOnlyAfterEnoughDetectionsAndValidHeight() = runTest {
        detect(true)
        repeat(19) { capture() }
        viewModel.updateHeight("1.4")
        viewModel.saveCalibration()
        advanceUntilIdle()
        verify(calibrator, never()).finishIntrinsicCalibration()
        capture()
        viewModel.updateHeight("NaN")
        viewModel.saveCalibration()
        advanceUntilIdle()
        verify(calibrator, never()).finishIntrinsicCalibration()
        val result = IntrinsicCalibResult(900.0, 901.0, 600.0, 363.0, doubleArrayOf(0.1, 0.2, 0.0, 0.0, 0.0),
            0.21, 20, 1280, 720, CameraModelType.PINHOLE)
        whenever(calibrator.finishIntrinsicCalibration()).thenReturn(Result.success(result))
        viewModel.updateHeight("1.4")
        viewModel.saveCalibration()
        advanceUntilIdle()
        val file = dir.root.resolve("calibration.yaml")
        val data = Yaml().load<Map<String, Any>>(file.readText())
        assertEquals(1.4, data["H_cam"])
        val camera = data["cam0"] as Map<*, *>
        assertEquals(listOf(900.0, 901.0, 600.0, 363.0), camera["intrinsics"])
        assertEquals(result.distortionCoeffs.toList(), camera["distortion_coeffs"])
        assertEquals(0.21, camera["reprojection_error"])
        assertEquals("initial_identity", data["extrinsics_status"])
        assertEquals(4, (data["T_cam_imu"] as List<*>).size)
    }

    @Test
    fun highErrorCannotOverwriteLastGoodCalibration() = runTest {
        val file = dir.root.resolve("calibration.yaml").apply { writeText("previous") }
        detect(true)
        repeat(20) { capture() }
        val result = IntrinsicCalibResult(900.0, 900.0, 640.0, 360.0, DoubleArray(5),
            0.5, 20, 1280, 720, CameraModelType.PINHOLE)
        whenever(calibrator.finishIntrinsicCalibration()).thenReturn(Result.success(result))
        viewModel.updateHeight("1.23")
        viewModel.saveCalibration()
        advanceUntilIdle()
        assertEquals("previous", file.readText())
        assertTrue(viewModel.uiState.value.message!!.contains("0.5"))
    }

    @Test
    fun packsOnlyLumaDespiteRowAndPixelPadding() {
        val input = ByteBuffer.wrap(byteArrayOf(99, 1, 0, 2, 0, 0, 3, 0, 4)).apply { position(1) }
        assertArrayEquals(byteArrayOf(1, 2, 3, 4), packLuma(input, 2, 2, 5, 2))
        assertEquals(1, input.position())
        val padded = ByteBuffer.wrap(byteArrayOf(1, 2, 0, 3, 4))
        assertArrayEquals(byteArrayOf(1, 2, 3, 4), packLuma(padded, 2, 2, 3, 1))
    }
}
