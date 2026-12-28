package com.vi.slam.android.ui

import android.content.Context
import android.view.Surface
import androidx.test.core.app.ApplicationProvider
import com.vi.slam.android.camera.CameraCaptureService
import com.vi.slam.android.camera.CameraInfo
import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.recorder.LocalRecorder
import com.vi.slam.android.recorder.VideoOutput
import com.vi.slam.android.sensor.IIMUCapture
import com.vi.slam.android.sensor.IMUCallback
import com.vi.slam.android.sensor.IMUSample
import com.vi.slam.android.sensor.SensorType
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.*
import org.junit.After
import org.junit.Assert.*
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.mockito.kotlin.*
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.shadows.ShadowSystemClock
import java.io.File
import java.time.Duration

@OptIn(ExperimentalCoroutinesApi::class)
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class MainViewModelTest {
    private val dispatcher = StandardTestDispatcher()
    private val preview = mock<Surface>()
    private val input = mock<Surface>()
    private val camera = mock<CameraCaptureService>()
    private val sensors = mock<IIMUCapture>()
    private lateinit var context: Context
    private lateinit var viewModel: MainViewModel
    private lateinit var calibration: File
    private var finalized = false

    @Before
    fun setup() {
        Dispatchers.setMain(dispatcher)
        context = ApplicationProvider.getApplicationContext()
        calibration = File(context.filesDir, LocalRecorder.CALIBRATION_FILENAME).apply { writeText("H_cam: 1.25") }
        whenever(preview.isValid).thenReturn(true)
        whenever(camera.cameraInfo).thenReturn(CameraInfo())
        val recorder = LocalRecorder(context) { file, config ->
            assertEquals(context.getExternalFilesDir("recordings"), config.outputDirectory)
            object : VideoOutput {
                override val surface = input
                override val name = "test.avc"
                override val hardwareAccelerated = true
                override fun finish(): List<Long> {
                    finalized = true
                    file.writeBytes(byteArrayOf(1))
                    return listOf(1000L)
                }
            }
        }
        viewModel = MainViewModel(context, recorder, camera = camera, imu = sensors, io = dispatcher)
    }

    @After
    fun tearDown() {
        Dispatchers.resetMain()
    }

    private fun captureTest(block: suspend TestScope.() -> Unit) = runTest {
        try {
            block()
        } finally {
            viewModel.detach(preview)
            runCurrent()
        }
    }

    @Test
    fun recordingRequiresALivePreview() = captureTest {
        viewModel.toggleRecording()
        runCurrent()
        val state = viewModel.uiState.value
        assertFalse(state.ready)
        assertFalse(state.isRecording)
        assertFalse(state.isStreaming)
        assertEquals(0, state.cameraFps)
        assertEquals(0, state.imuRate)
        assertEquals(ConnectionStatus.DISCONNECTED, state.connectionStatus)
        verifyNoInteractions(sensors)
    }

    private suspend fun TestScope.record() {
        viewModel.attach(preview)
        runCurrent()
        assertTrue(viewModel.uiState.value.ready)
        viewModel.toggleRecording()
        viewModel.toggleRecording()
        runCurrent()
        assertTrue(viewModel.uiState.value.isRecording)
        val frame = argumentCaptor<(FrameTiming) -> Unit>()
        verify(camera).configure(eq(input), frame.capture())
        frame.firstValue(FrameTiming(1_000_000, 100, 0))
        val raw = argumentCaptor<IMUCallback>()
        verify(sensors).registerCallback(raw.capture())
        repeat(10) { i ->
            raw.firstValue(IMUSample(i * 1_000_000L, SensorType.ACCELEROMETER, 0f, 0f, 9.8f))
            if (i < 8) raw.firstValue(IMUSample(i * 1_000_000L, SensorType.GYROSCOPE, 1f, 0f, 0f))
        }
    }

    @Test
    fun reportsSlowerSensorRateAndRestoresPreviewAfterStop() = captureTest {
        record()
        ShadowSystemClock.advanceBy(Duration.ofSeconds(1))
        advanceTimeBy(1000)
        runCurrent()
        assertEquals(1, viewModel.uiState.value.cameraFps)
        assertEquals(8, viewModel.uiState.value.imuRate)
        viewModel.toggleRecording()
        runCurrent()
        assertTrue(finalized)
        verify(camera).closeSession()
        verify(camera).configure(isNull(), any())
        assertFalse(viewModel.uiState.value.isRecording)
        assertNull(viewModel.uiState.value.recordingError)
        assertFalse(viewModel.uiState.value.isStreaming)
    }

    @Test
    fun lifecycleStopFinalizesAndUnregistersSensors() = captureTest {
        record()
        viewModel.detach(preview)
        runCurrent()
        assertTrue(finalized)
        verify(camera).stopCapture()
        verify(sensors).stopCapture()
        verify(sensors).unregisterCallback(any())
        assertFalse(viewModel.uiState.value.isRecording)
        assertFalse(viewModel.uiState.value.ready)
        assertNull(viewModel.uiState.value.recordingError)
    }

    @Test
    fun missingCalibrationShowsActionableErrorAndKeepsPreview() = captureTest {
        calibration.delete()
        viewModel.attach(preview)
        runCurrent()
        viewModel.toggleRecording()
        runCurrent()
        assertTrue(viewModel.uiState.value.ready)
        assertTrue(viewModel.uiState.value.recordingError!!.contains("calibration"))
        assertFalse(viewModel.uiState.value.isRecording)
        assertFalse(finalized)
    }

    @Test
    fun ignoresStaleSurfaceDetachment() = captureTest {
        viewModel.attach(preview)
        runCurrent()
        viewModel.detach(mock())
        runCurrent()
        assertTrue(viewModel.uiState.value.ready)
        verify(sensors, never()).stopCapture()
        verify(camera, never()).stopCapture()
    }
}
