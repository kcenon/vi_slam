package com.vi.slam.android.ui

import androidx.compose.foundation.layout.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.ui.unit.dp
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier

@Composable
fun MainScreen(
    viewModel: MainViewModel,
    onSettingsClick: () -> Unit = {},
    onCalibrationClick: () -> Unit = {},
    onHistoryClick: () -> Unit = {},
    modifier: Modifier = Modifier
) {
    val uiState by viewModel.uiState.collectAsState()

    Surface(
        modifier = modifier.fillMaxSize(),
        color = MaterialTheme.colorScheme.background
    ) {
        Box(modifier = Modifier.fillMaxSize()) {
            // Camera preview (background layer)
            CameraPreview(
                viewModel = viewModel,
                modifier = Modifier.fillMaxSize()
            )

            // Status bar (top layer)
            Column(
                modifier = Modifier.fillMaxSize()
            ) {
                StatusBar(
                    cameraFps = uiState.cameraFps,
                    imuRate = uiState.imuRate,
                    connectionStatus = uiState.connectionStatus,
                    isRecording = uiState.isRecording
                )

                // Control buttons (bottom layer)
                uiState.recordingError?.let { message ->
                    Surface(color = MaterialTheme.colorScheme.errorContainer) {
                        Text(message, modifier = Modifier.padding(12.dp))
                    }
                }
                ControlButtons(
                    isRecording = uiState.isRecording,
                    canRecord = uiState.ready && !uiState.busy,
                    busy = uiState.busy,
                    onRecordClick = { viewModel.toggleRecording() },
                    onSettingsClick = onSettingsClick,
                    onCalibrationClick = onCalibrationClick,
                    onHistoryClick = onHistoryClick,
                    modifier = Modifier.fillMaxSize()
                )
            }
        }
    }
}
