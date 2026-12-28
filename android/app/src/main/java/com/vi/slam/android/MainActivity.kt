package com.vi.slam.android

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.BackHandler
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.material3.MaterialTheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.core.content.ContextCompat
import androidx.lifecycle.viewmodel.compose.viewModel
import androidx.lifecycle.viewmodel.initializer
import androidx.lifecycle.viewmodel.viewModelFactory
import com.vi.slam.android.ui.MainViewModel
import com.vi.slam.android.ui.CalibrationScreen
import org.opencv.android.OpenCVLoader
import com.vi.slam.android.ui.HistoryScreen
import com.vi.slam.android.ui.MainScreen
import com.vi.slam.android.ui.SettingsScreen

class MainActivity : ComponentActivity() {

    private var cameraGranted by mutableStateOf(false)
    private val requestCamera = registerForActivityResult(ActivityResultContracts.RequestPermission()) {
        cameraGranted = it
    }

    override fun onResume() {
        super.onResume()
        cameraGranted = ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // Request camera permissions if not granted
        val openCvReady = runCatching { OpenCVLoader.initLocal() }.getOrDefault(false)
        cameraGranted = ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED
        if (!cameraGranted) requestCamera.launch(Manifest.permission.CAMERA)
        setContent {
            VISLAMTheme {
                if (cameraGranted) VISLAMApp(applicationContext, openCvReady)
                else androidx.compose.material3.Button(onClick = { requestCamera.launch(Manifest.permission.CAMERA) }) {
                    androidx.compose.material3.Text("Grant camera permission")
                }
            }
        }
    }
}

@Composable
fun VISLAMApp(context: Context, openCvReady: Boolean) {
    val capture: MainViewModel = viewModel(factory = viewModelFactory {
        initializer { MainViewModel(context) }
    })
    var currentScreen by remember { mutableStateOf<Screen>(Screen.Main) }

    BackHandler(enabled = currentScreen != Screen.Main) { currentScreen = Screen.Main }
    when (currentScreen) {
        Screen.Main -> {
            MainScreen(
                viewModel = capture,
                onSettingsClick = {
                    currentScreen = Screen.Settings
                },
                onCalibrationClick = {
                    currentScreen = Screen.Calibration
                },
                onHistoryClick = {
                    currentScreen = Screen.History
                }
            )
        }
        Screen.Settings -> {
            SettingsScreen(
                onBackClick = {
                    currentScreen = Screen.Main
                }
            )
        }
        Screen.History -> {
            HistoryScreen(
                onBackClick = {
                    currentScreen = Screen.Main
                }
            )
        }
        Screen.Calibration -> {
            CalibrationScreen(
                capture = capture,
                openCvReady = openCvReady,
                onBackClick = {
                    currentScreen = Screen.Main
                }
            )
        }
    }
}

sealed class Screen {
    data object Main : Screen()
    data object Settings : Screen()
    data object History : Screen()
    data object Calibration : Screen()
}

@Composable
fun VISLAMTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        content = content
    )
}
