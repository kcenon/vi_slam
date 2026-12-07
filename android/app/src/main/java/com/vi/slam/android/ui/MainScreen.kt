package com.vi.slam.android.ui

import android.content.Context
import androidx.compose.foundation.layout.*
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.lifecycle.viewmodel.compose.viewModel
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.viewmodel.initializer
import androidx.lifecycle.viewmodel.viewModelFactory
import com.vi.slam.android.data.SettingsRepository

/**
 * Main screen of the VI-SLAM application.
 * Shows camera preview, control buttons, and status information.
 *
 * @param context Application context for ViewModel initialization
 * @param viewModel ViewModel managing the main screen state
 * @param onSettingsClick Callback when settings button is clicked
 * @param onCalibrationClick Callback when calibration button is clicked
 * @param onHistoryClick Callback when history button is clicked
 * @param modifier Modifier for the screen container
 */
@Composable
fun MainScreen(
    context: Context,
    viewModel: MainViewModel = viewModel(
        factory = viewModelFactory {
            initializer {
                MainViewModel(
                    context = context,
                    settingsRepository = SettingsRepository(context)
                )
            }
        }
    ),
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
                ControlButtons(
                    isRecording = uiState.isRecording,
                    isStreaming = uiState.isStreaming,
                    onRecordClick = { viewModel.toggleRecording() },
                    onStreamClick = { viewModel.toggleStreaming() },
                    onSettingsClick = onSettingsClick,
                    onCalibrationClick = onCalibrationClick,
                    onHistoryClick = onHistoryClick,
                    modifier = Modifier.fillMaxSize()
                )
            }
        }
    }
}
