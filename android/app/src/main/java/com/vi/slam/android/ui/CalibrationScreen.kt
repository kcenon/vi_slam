package com.vi.slam.android.ui

import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.lifecycle.viewmodel.compose.viewModel
import java.util.Locale

@Composable
fun CalibrationScreen(
    capture: MainViewModel,
    openCvReady: Boolean,
    onBackClick: () -> Unit,
    viewModel: CalibrationViewModel = viewModel()
) {
    val state by viewModel.uiState.collectAsState()
    val camera by capture.uiState.collectAsState()
    val minimum = viewModel.minimumCaptures
    Column(Modifier.fillMaxSize().imePadding().padding(12.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
            TextButton(onClick = onBackClick) { Text("Back") }
            Text("Camera calibration", style = MaterialTheme.typography.headlineSmall)
        }
        if (!openCvReady) {
            Text("OpenCV initialization failed. Restart the app before calibrating.")
            return@Column
        }
        CameraPreview(capture, Modifier.fillMaxWidth().weight(1f), viewModel.onFrame)
        Column(
            Modifier.fillMaxWidth().weight(1f).verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Text("Use a 9 x 6 inner-corner checkerboard with 25 mm squares. Vary angle, distance and position.")
            Text("Detected ${state.checkerboardCaptureCount} / $minimum     Regions ${state.coveredRegions} / 9")
            camera.recordingError?.let { Text(it, color = MaterialTheme.colorScheme.error) }
            state.message?.let { Text(it) }
            state.result?.let { Text(String.format(Locale.US, "Reprojection RMS %.3f px", it.reprojectionError)) }
            if (state.isProcessing) LinearProgressIndicator(Modifier.fillMaxWidth())
            OutlinedTextField(
                value = state.height,
                onValueChange = viewModel::updateHeight,
                label = { Text("Camera height above ground (m)") },
                singleLine = true,
                enabled = !state.isProcessing,
                keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                isError = state.height.isNotEmpty() && state.heightMeters == null,
                modifier = Modifier.fillMaxWidth()
            )
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = viewModel::captureCheckerboard,
                    enabled = camera.ready && !state.isProcessing && state.result == null
                ) { Text("Capture") }
                Button(
                    onClick = viewModel::saveCalibration,
                    enabled = !state.isProcessing && state.checkerboardCaptureCount >= minimum && state.heightMeters != null
                ) { Text("Save") }
                TextButton(onClick = viewModel::restart, enabled = !state.isProcessing) { Text("Reset") }
            }
        }
    }
}
