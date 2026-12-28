package com.vi.slam.android.ui

import android.content.Context
import android.os.SystemClock
import android.util.Log
import android.util.Size
import android.view.Surface
import androidx.lifecycle.ViewModel
import com.vi.slam.android.camera.Camera2Wrapper
import com.vi.slam.android.camera.CameraCaptureService
import com.vi.slam.android.camera.CaptureConfig
import com.vi.slam.android.camera.FrameCallback
import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.data.AppSettings
import com.vi.slam.android.data.SettingsRepository
import com.vi.slam.android.recorder.IRecorder
import com.vi.slam.android.recorder.LocalRecorder
import com.vi.slam.android.recorder.RecorderConfig
import com.vi.slam.android.sensor.IIMUCapture
import com.vi.slam.android.sensor.IMUCallback
import com.vi.slam.android.sensor.IMUCaptureService
import com.vi.slam.android.sensor.SensorType
import com.vi.slam.android.streaming.ConnectionListener
import com.vi.slam.android.streaming.WebRtcConnectionManager
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeoutOrNull
import org.webrtc.DataChannel
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.roundToInt

class MainViewModel(
    private val context: Context,
    private val recorder: IRecorder = LocalRecorder(context),
    private val settingsRepository: SettingsRepository? = null,
    private val camera: CameraCaptureService = CameraCaptureService(Camera2Wrapper(context)),
    private val imu: IIMUCapture = IMUCaptureService.create(context),
    private val io: CoroutineDispatcher = Dispatchers.IO
) : ViewModel() {
    companion object {
        private const val TAG = "MainViewModel"
        const val WIDTH = 1280
        const val HEIGHT = 720
    }

    private val _uiState = MutableStateFlow(MainUiState())
    val uiState: StateFlow<MainUiState> = _uiState.asStateFlow()
    private var connectionManager: WebRtcConnectionManager? = null

    // Serialize surface replacement, recording, and final EOS even when the activity is destroyed.
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Main.immediate)
    private val transition = Mutex()
    private var preview: Surface? = null
    private var calibration: FrameCallback? = null
    private var rates: Job? = null
    private val frames = AtomicInteger()
    private val accelerometer = AtomicInteger()
    private val gyroscope = AtomicInteger()
    @Volatile private var lastAccelNs = 0L
    @Volatile private var lastGyroNs = 0L
    @Volatile private var endOfReadoutNs = 0L
    private val onSample: IMUCallback = { sample ->
        if (recorder.isEnabled()) recorder.onImuSample(sample)
        if (sample.type == SensorType.ACCELEROMETER) {
            accelerometer.incrementAndGet()
            lastAccelNs = sample.timestampNs
        } else {
            gyroscope.incrementAndGet()
            lastGyroNs = sample.timestampNs
        }
    }
    private val previewFrame: (FrameTiming) -> Unit = { frames.incrementAndGet() }

    private fun change(block: suspend () -> Unit) = scope.launch {
        transition.withLock {
            try {
                withContext(io) { block() }
            } catch (e: Exception) {
                Log.e(TAG, "Capture failed", e)
                _uiState.update { it.copy(recordingError = e.message ?: "Capture failed") }
            } finally {
                _uiState.update { it.copy(busy = false) }
            }
        }
    }

    fun attach(surface: Surface, calibrationFrame: FrameCallback? = null) {
        change {
            if (!surface.isValid) return@change
            release()
            preview = surface
            calibration = calibrationFrame
            _uiState.update { it.copy(recordingError = null) }
            try {
                calibrationFrame?.let(camera::registerFrameCallback)
                imu.registerCallback(onSample)
                imu.startCapture()
                camera.open(CaptureConfig(Size(WIDTH, HEIGHT), 30), surface, previewFrame) { failure ->
                    change {
                        if (preview === surface) {
                            release()
                            throw failure
                        }
                    }
                }
                startRates()
                _uiState.update { it.copy(ready = true) }
            } catch (e: Exception) {
                release()
                throw e
            }
        }
    }

    fun detach(surface: Surface) {
        change { if (preview === surface) release() }
    }

    private fun startRates() {
        frames.set(0)
        accelerometer.set(0)
        gyroscope.set(0)
        rates = scope.launch {
            var previous = SystemClock.elapsedRealtime()
            while (true) {
                delay(1000)
                val now = SystemClock.elapsedRealtime()
                val seconds = (now - previous).coerceAtLeast(1) / 1000.0
                previous = now
                val fps = (frames.getAndSet(0) / seconds).roundToInt()
                val hz = (minOf(accelerometer.getAndSet(0), gyroscope.getAndSet(0)) / seconds).roundToInt()
                _uiState.update { it.copy(cameraFps = fps, imuRate = hz) }
            }
        }
    }

    fun toggleRecording() {
        val state = _uiState.value
        if (!state.ready || state.busy) return
        _uiState.update { it.copy(busy = true, recordingError = null) }
        change {
            if (preview == null || calibration != null) return@change
            if (recorder.isEnabled()) {
                camera.closeSession()
                try {
                    finishRecording()
                } finally {
                    restorePreview()
                }
            } else {
                val config = RecorderConfig(LocalRecorder.recordingsDirectory(context), cameraInfo = camera.cameraInfo)
                recorder.initialize(config).getOrThrow()
                endOfReadoutNs = 0L
                recorder.startRecording().getOrThrow()
                try {
                    camera.configure(recorder.inputSurface) { frame ->
                        frames.incrementAndGet()
                        endOfReadoutNs = frame.startNs + (frame.exposureNs ?: 0L) + (frame.rollingSkewNs ?: 0L)
                        recorder.onFrame(frame)
                    }
                    _uiState.update { it.copy(isRecording = true) }
                } catch (e: Exception) {
                    camera.closeSession()
                    recorder.stopRecording()
                    restorePreview()
                    throw e
                }
            }
        }
    }

    private suspend fun restorePreview() {
        try {
            camera.configure(null, previewFrame)
        } catch (e: Exception) {
            release()
            throw e
        }
    }

    private suspend fun finishRecording() {
        try {
            // Delayed sensor batches can arrive after the final camera result.
            if (camera.cameraInfo.timestampSource == "REALTIME") {
                withTimeoutOrNull(300) {
                    while (minOf(lastAccelNs, lastGyroNs) < endOfReadoutNs) delay(5)
                }
            }
            val summary = recorder.stopRecording().getOrThrow()
            Log.i(TAG, "Saved ${summary.recordingId}, ${summary.frameCount} frames, ${summary.imuSampleCount} samples")
        } finally {
            _uiState.update { it.copy(isRecording = false) }
        }
    }

    private suspend fun release() {
        if (preview == null) return
        preview = null
        rates?.cancel()
        _uiState.update { it.copy(ready = false, cameraFps = 0, imuRate = 0) }
        try {
            camera.stopCapture()
        } finally {
            calibration?.let(camera::unregisterFrameCallback)
            calibration = null
            try {
                if (recorder.isEnabled()) finishRecording()
            } finally {
                imu.stopCapture()
                imu.unregisterCallback(onSample)
            }
        }
    }

    private suspend fun loadSettings(): AppSettings {
        return try {
            settingsRepository?.settingsFlow?.first() ?: AppSettings()
        } catch (e: Exception) {
            Log.w(TAG, "Failed to load settings, using defaults", e)
            AppSettings()
        }
    }

    private suspend fun startStreaming() {
        try {
            // Update UI to show connecting state
            _uiState.value = _uiState.value.copy(
                isStreaming = true,
                connectionStatus = ConnectionStatus.CONNECTING,
                streamingError = null
            )

            // Initialize connection manager if needed
            if (connectionManager == null) {
                val settings = loadSettings()
                val signalingUrl = "ws://${settings.serverIp}:${settings.serverPort}/signaling"

                connectionManager = WebRtcConnectionManager(
                    context = context,
                    signalingServerUrl = signalingUrl,
                    iceServers = emptyList(),
                    listener = object : ConnectionListener {
                        override fun onConnected() {
                            Log.i(TAG, "WebRTC connection established")
                            _uiState.value = _uiState.value.copy(
                                connectionStatus = ConnectionStatus.CONNECTED,
                                streamingError = null
                            )
                        }

                        override fun onDisconnected(reason: String) {
                            Log.w(TAG, "WebRTC disconnected: $reason")
                            _uiState.value = _uiState.value.copy(
                                isStreaming = false,
                                connectionStatus = ConnectionStatus.DISCONNECTED,
                                streamingError = reason
                            )
                        }

                        override fun onDataChannelReady(channel: DataChannel) {
                            Log.i(TAG, "DataChannel ready: ${channel.label()}")
                        }

                        override fun onError(message: String) {
                            Log.e(TAG, "WebRTC error: $message")
                            _uiState.value = _uiState.value.copy(
                                isStreaming = false,
                                connectionStatus = ConnectionStatus.ERROR,
                                streamingError = message
                            )
                        }
                    }
                )

                connectionManager?.initialize()
                Log.i(TAG, "WebRTC connection manager initialized for $signalingUrl")
            }

            // Start connection as offerer (Android app initiates)
            connectionManager?.startAsOfferer()
            Log.i(TAG, "WebRTC connection started")

        } catch (e: Exception) {
            Log.e(TAG, "Exception during streaming start", e)
            _uiState.value = _uiState.value.copy(
                isStreaming = false,
                connectionStatus = ConnectionStatus.ERROR,
                streamingError = "Error: ${e.message}"
            )
        }
    }

    private suspend fun stopStreaming() {
        try {
            connectionManager?.disconnect()
            connectionManager = null
            Log.i(TAG, "WebRTC connection stopped")

            _uiState.value = _uiState.value.copy(
                isStreaming = false,
                connectionStatus = ConnectionStatus.DISCONNECTED,
                streamingError = null
            )
        } catch (e: Exception) {
            connectionManager = null
            Log.e(TAG, "Exception during streaming stop", e)
            _uiState.value = _uiState.value.copy(
                isStreaming = false,
                connectionStatus = ConnectionStatus.DISCONNECTED,
                streamingError = "Error: ${e.message}"
            )
        }
    }

    override fun onCleared() {
        super.onCleared()
        change { release() }.invokeOnCompletion { scope.cancel() }
        if (_uiState.value.isStreaming) {
            try {
                connectionManager?.disconnect()
            } catch (e: Exception) {
                Log.e(TAG, "Failed to disconnect streaming on clear", e)
            }
        }
        connectionManager = null
    }
}

/**
 * UI state for the main screen.
 */
data class MainUiState(
    val ready: Boolean = false,
    val busy: Boolean = false,
    val isRecording: Boolean = false,
    val isStreaming: Boolean = false,
    val cameraFps: Int = 0,
    val imuRate: Int = 0,
    val connectionStatus: ConnectionStatus = ConnectionStatus.DISCONNECTED,
    val recordingError: String? = null,
    val streamingError: String? = null
)

/**
 * Connection status for streaming.
 */
enum class ConnectionStatus {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
    ERROR
}
