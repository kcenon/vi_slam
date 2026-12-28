package com.vi.slam.android.ui

import android.app.Application
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.vi.slam.android.calibration.CalibrationExporter
import com.vi.slam.android.calibration.IntrinsicCalibConfig
import com.vi.slam.android.calibration.IntrinsicCalibResult
import com.vi.slam.android.calibration.IntrinsicCalibrator
import com.vi.slam.android.calibration.TargetSize
import com.vi.slam.android.camera.FrameCallback
import com.vi.slam.android.recorder.LocalRecorder
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeoutOrNull
import java.io.File
import java.nio.ByteBuffer
import java.util.concurrent.atomic.AtomicReference

internal fun packLuma(buffer: ByteBuffer, width: Int, height: Int, rowStride: Int, pixelStride: Int): ByteArray {
    val source = buffer.duplicate()
    val start = source.position()
    val packed = ByteArray(width * height)
    for (row in 0 until height) {
        val base = start + row * rowStride
        if (pixelStride == 1) {
            source.position(base)
            source.get(packed, row * width, width)
        } else {
            for (col in 0 until width) packed[row * width + col] = source.get(base + col * pixelStride)
        }
    }
    return packed
}

data class CalibrationUiState(
    val checkerboardCaptureCount: Int = 0,
    val coveredRegions: Int = 0,
    val height: String = "",
    val isProcessing: Boolean = false,
    val result: IntrinsicCalibResult? = null,
    val message: String? = null
) {
    val heightMeters get() = height.toDoubleOrNull()?.takeIf { it.isFinite() && it > 0.0 }
}

class CalibrationViewModel @JvmOverloads constructor(
    application: Application,
    private val calibrator: IntrinsicCalibrator = IntrinsicCalibrator(),
    private val worker: CoroutineDispatcher = Dispatchers.Default
) : AndroidViewModel(application) {
    private val config = IntrinsicCalibConfig(targetSize = TargetSize(9, 6, 0.025))
    val minimumCaptures = config.minCaptures
    private val _uiState = MutableStateFlow(CalibrationUiState())
    val uiState = _uiState.asStateFlow()
    private val pending = AtomicReference<CompletableDeferred<ByteArray>?>(null)
    private val output = File(application.filesDir, LocalRecorder.CALIBRATION_FILENAME)

    init {
        calibrator.startIntrinsicCalibration(config).getOrThrow()
        if (output.isFile) _uiState.update { it.copy(message = "A saved calibration is available for recordings.") }
    }

    val onFrame: FrameCallback = { image, _ ->
        pending.getAndSet(null)?.let { request ->
            try {
                check(image.width == MainViewModel.WIDTH && image.height == MainViewModel.HEIGHT)
                val y = image.planes.first()
                request.complete(packLuma(y.buffer, image.width, image.height, y.rowStride, y.pixelStride))
            } catch (e: Exception) {
                request.completeExceptionally(e)
            }
        }
    }

    fun updateHeight(text: String) {
        _uiState.update { it.copy(height = text) }
    }

    fun captureCheckerboard() {
        if (uiState.value.isProcessing || uiState.value.result != null) return
        val request = CompletableDeferred<ByteArray>()
        pending.set(request)
        _uiState.update { it.copy(isProcessing = true, message = null) }
        viewModelScope.launch {
            try {
                val frame = withTimeoutOrNull(3000) { request.await() } ?: error("No camera image received")
                val capture = withContext(worker) {
                    calibrator.captureCalibrationImage(frame, MainViewModel.WIDTH, MainViewModel.HEIGHT).getOrThrow()
                }
                _uiState.update {
                    if (capture.cornersDetected) it.copy(
                        checkerboardCaptureCount = it.checkerboardCaptureCount + 1,
                        coveredRegions = calibrator.getCoverageMap().coveredRegions
                    ) else it.copy(message = "Board not detected. Show all 9 x 6 inner corners.")
                }
            } catch (e: Exception) {
                _uiState.update { it.copy(message = e.message) }
            } finally {
                pending.compareAndSet(request, null)
                _uiState.update { it.copy(isProcessing = false) }
            }
        }
    }

    fun saveCalibration() {
        val state = uiState.value
        val height = state.heightMeters ?: return
        if (state.isProcessing || state.checkerboardCaptureCount < minimumCaptures) return
        _uiState.update { it.copy(isProcessing = true, message = null) }
        viewModelScope.launch {
            try {
                val result = state.result ?: withContext(worker) {
                    calibrator.finishIntrinsicCalibration().getOrThrow()
                }
                _uiState.update { it.copy(result = result) }
                withContext(worker) { CalibrationExporter().exportParkingCalibration(result, height, output) }
                _uiState.update { it.copy(message = "Saved calibration.yaml for new recordings.") }
            } catch (e: Exception) {
                if (uiState.value.result == null) restart()
                _uiState.update { it.copy(message = e.message) }
            } finally {
                _uiState.update { it.copy(isProcessing = false) }
            }
        }
    }

    fun restart() {
        calibrator.reset()
        calibrator.startIntrinsicCalibration(config).getOrThrow()
        _uiState.update { CalibrationUiState(height = it.height) }
    }

    override fun onCleared() {
        pending.getAndSet(null)?.cancel()
        calibrator.reset()
        super.onCleared()
    }
}

/**
 * Calibration quality levels.
 */
enum class CalibrationQuality(val label: String) {
    EXCELLENT("Excellent"),
    GOOD("Good"),
    FAIR("Fair"),
    POOR("Poor")
}
