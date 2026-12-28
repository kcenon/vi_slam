package com.vi.slam.android.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.*
import androidx.compose.material3.*
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import androidx.compose.foundation.Canvas
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics

@Composable
fun ControlButtons(
    isRecording: Boolean,
    canRecord: Boolean,
    busy: Boolean,
    onRecordClick: () -> Unit,
    onSettingsClick: () -> Unit,
    onCalibrationClick: () -> Unit,
    onHistoryClick: () -> Unit,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier
            .fillMaxWidth()
            .padding(16.dp),
        horizontalAlignment = Alignment.CenterHorizontally
    ) {
        // Top row: Settings, Calibration, and History buttons
        Row(
            modifier = Modifier.align(Alignment.End)
                .background(MaterialTheme.colorScheme.surface.copy(alpha = 0.9f), CircleShape),
            verticalAlignment = Alignment.CenterVertically
        ) {
            // History button
            IconButton(onClick = onHistoryClick, enabled = !isRecording && !busy) {
                Icon(
                    imageVector = Icons.Default.List,
                    contentDescription = "History"
                )
            }

            Spacer(modifier = Modifier.width(8.dp))

            // Calibration button
            IconButton(onClick = onCalibrationClick, enabled = !isRecording && !busy) {
                Icon(
                    imageVector = Icons.Default.Build,
                    contentDescription = "Calibration"
                )
            }

            Spacer(modifier = Modifier.width(8.dp))

            // Settings button
            IconButton(onClick = onSettingsClick, enabled = !isRecording && !busy) {
                Icon(
                    imageVector = Icons.Default.Settings,
                    contentDescription = "Settings"
                )
            }
        }

        Spacer(modifier = Modifier.weight(1f))

        // Bottom row: Record and Stream buttons
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceEvenly,
            verticalAlignment = Alignment.CenterVertically
        ) {
            // Record button
            RecordButton(
                isRecording = isRecording,
                enabled = canRecord,
                onClick = onRecordClick
            )

            // Stream button
            FilledIconButton(enabled = false, onClick = {}, modifier = Modifier.size(72.dp)) {
                Icon(Icons.Default.Send, "Streaming disabled", Modifier.size(36.dp))
            }
        }
    }
}

@Composable
private fun RecordButton(isRecording: Boolean, enabled: Boolean, onClick: () -> Unit) {
    FilledIconButton(
        enabled = enabled,
        onClick = onClick,
        modifier = Modifier.size(72.dp).semantics {
            contentDescription = if (isRecording) "Stop recording" else "Start recording"
        },
        shape = CircleShape,
        colors = IconButtonDefaults.filledIconButtonColors(
            containerColor = if (isRecording) Color.Red else MaterialTheme.colorScheme.error
        )
    ) {
        Canvas(modifier = Modifier.size(32.dp)) {
            if (isRecording) drawRect(color = Color.White)
            else drawCircle(color = Color.White)
        }
    }
}
