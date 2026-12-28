package com.vi.slam.android.ui

import android.content.res.Configuration
import android.view.SurfaceHolder
import android.view.SurfaceView
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalLifecycleOwner
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import com.vi.slam.android.camera.FrameCallback

@Composable
fun CameraPreview(
    viewModel: MainViewModel,
    modifier: Modifier = Modifier,
    calibrationFrame: FrameCallback? = null
) {
    val context = LocalContext.current
    val lifecycle = LocalLifecycleOwner.current.lifecycle
    val view = remember(context) {
        SurfaceView(context).apply {
            holder.setFixedSize(MainViewModel.WIDTH, MainViewModel.HEIGHT)
            keepScreenOn = true
        }
    }
    DisposableEffect(view, lifecycle, viewModel, calibrationFrame) {
        var attached = false
        fun update(available: Boolean) {
            val active = available && lifecycle.currentState.isAtLeast(Lifecycle.State.STARTED)
            if (active == attached) return
            attached = active
            if (active) viewModel.attach(view.holder.surface, calibrationFrame)
            else viewModel.detach(view.holder.surface)
        }
        val listener = object : SurfaceHolder.Callback {
            override fun surfaceCreated(holder: SurfaceHolder) = Unit
            override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) =
                update(holder.surface.isValid)
            override fun surfaceDestroyed(holder: SurfaceHolder) = update(false)
        }
        val observer = LifecycleEventObserver { _, _ -> update(view.holder.surface.isValid) }
        view.holder.addCallback(listener)
        lifecycle.addObserver(observer)
        onDispose {
            lifecycle.removeObserver(observer)
            view.holder.removeCallback(listener)
            update(false)
        }
    }
    val portrait = LocalConfiguration.current.orientation == Configuration.ORIENTATION_PORTRAIT
    Box(modifier.background(Color.Black), contentAlignment = Alignment.Center) {
        AndroidView(factory = { view }, modifier = Modifier.aspectRatio(if (portrait) 9f / 16f else 16f / 9f))
    }
}
