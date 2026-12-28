package com.vi.slam.android.camera

import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.ImageReader
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.view.Surface
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.withTimeout
import kotlinx.coroutines.withTimeoutOrNull
import java.util.concurrent.CopyOnWriteArrayList

/** One device owner. The preview shares a session with either the encoder or calibration reader. */
class CameraCaptureService(private val cameraWrapper: Camera2Wrapper) : ICameraCapture {
    private var device: CameraDevice? = null
    @Volatile private var session: CameraCaptureSession? = null
    private var closed: CompletableDeferred<Unit>? = null
    private var reader: ImageReader? = null
    private var thread: HandlerThread? = null
    private lateinit var handler: Handler
    private val callbacks = CopyOnWriteArrayList<FrameCallback>()
    private var preview: Surface? = null
    private lateinit var configuration: CaptureConfig
    private var onError: (Exception) -> Unit = {}
    var cameraInfo = CameraInfo()
        private set

    override suspend fun startCapture(config: CaptureConfig) {
        open(config, null, {}, {})
    }

    suspend fun open(
        config: CaptureConfig, previewSurface: Surface?,
        onFrame: (FrameTiming) -> Unit, onFailure: (Exception) -> Unit
    ) {
        stopCapture()
        val id = cameraWrapper.getCameraIdList().firstOrNull {
            cameraWrapper.characteristics(it)[CameraCharacteristics.LENS_FACING] == CameraCharacteristics.LENS_FACING_BACK
        } ?: throw CameraException("Rear camera unavailable")
        preview = previewSurface
        configuration = config
        onError = onFailure
        thread = HandlerThread("Camera2 capture").apply {
            start()
            handler = Handler(looper)
        }
        try {
            device = withTimeout(5_000) {
                cameraWrapper.openCamera(id, handler, onFailure).getOrThrow()
            }
            configure(null, onFrame)
        } catch (e: Exception) {
            stopCapture()
            throw e
        }
    }

    suspend fun configure(encoder: Surface?, onFrame: (FrameTiming) -> Unit) {
        closeSession()
        val camera = checkNotNull(device)
        val config = configuration
        val policy = ParkingCapturePolicy(cameraWrapper.characteristics(camera.id), cameraWrapper.checkCameraLevel(camera.id))
        cameraInfo = policy.info
        val targets = listOfNotNull(preview, encoder).toMutableList()
        if (targets.isEmpty() || (encoder == null && callbacks.isNotEmpty())) {
            val format = if (config.format == ImageFormat.JPEG) android.graphics.ImageFormat.JPEG
                else android.graphics.ImageFormat.YUV_420_888
            reader = ImageReader.newInstance(config.resolution.width, config.resolution.height, format, 2).apply {
                setOnImageAvailableListener({ source ->
                    try {
                        source.acquireLatestImage()?.use { image ->
                            for (callback in callbacks) callback(image, image.timestamp)
                        }
                    } catch (e: Exception) {
                        Log.w("Camera2", "Unable to read calibration frame", e)
                    }
                }, handler)
                targets.add(surface)
            }
        }
        check(targets.all { it.isValid }) { "Invalid camera target" }
        val ready = CompletableDeferred<CameraCaptureSession>()
        val finished = CompletableDeferred<Unit>()
        closed = finished
        val listener = object : CameraCaptureSession.StateCallback() {
            override fun onConfigured(value: CameraCaptureSession) {
                if (!ready.complete(value)) value.close()
            }
            override fun onConfigureFailed(value: CameraCaptureSession) {
                ready.completeExceptionally(CameraException("Camera rejected the configured surfaces"))
                value.close()
            }
            override fun onClosed(value: CameraCaptureSession) {
                finished.complete(Unit)
            }
        }
        if (Build.VERSION.SDK_INT >= 33 && encoder != null) {
            val outputs = targets.map { target ->
                OutputConfiguration(target).apply {
                    if (target === encoder) timestampBase = OutputConfiguration.TIMESTAMP_BASE_SENSOR
                }
            }
            camera.createCaptureSession(SessionConfiguration(
                SessionConfiguration.SESSION_REGULAR, outputs, { handler.post(it) }, listener
            ))
        } else {
            @Suppress("DEPRECATION")
            camera.createCaptureSession(targets, listener, handler)
        }
        val active = try {
            withTimeout(5_000) { ready.await() }
        } finally {
            ready.cancel()
        }
        session = active
        val builder = camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
        targets.forEach(builder::addTarget)
        val triggerFocus = policy.configure(builder, config.fps)
        val callback = object : CameraCaptureSession.CaptureCallback() {
            override fun onCaptureCompleted(
                current: CameraCaptureSession, request: CaptureRequest, result: TotalCaptureResult
            ) {
                val startNs = result[CaptureResult.SENSOR_TIMESTAMP]
                if (startNs != null) {
                    onFrame(FrameTiming(startNs, result[CaptureResult.SENSOR_EXPOSURE_TIME],
                        result[CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW]))
                }
                try {
                    if (session === current && policy.updateExposure(builder, result)) {
                        current.setRepeatingRequest(builder.build(), this, handler)
                    }
                } catch (e: Exception) {
                    if (session === current) onError(e)
                }
            }
        }
        // AUTO stays locked after this single trigger. IDLE does not cancel a converged AF scan.
        if (triggerFocus) {
            builder.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_START)
            active.capture(builder.build(), callback, handler)
            builder.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_IDLE)
        }
        active.setRepeatingRequest(builder.build(), callback, handler)
    }

    /** Wait for in-flight callbacks and buffers before the recorder signals EOS. */
    suspend fun closeSession() {
        val active = session
        session = null
        if (active != null) {
            active.close()
            withTimeoutOrNull(3_000) { closed?.await() }
        }
        closed = null
        reader?.close()
        reader = null
    }

    override suspend fun stopCapture() {
        closeSession()
        device?.close()
        device = null
        preview = null
        thread?.quitSafely()
        thread = null
    }

    override fun registerFrameCallback(callback: FrameCallback) {
        callbacks.addIfAbsent(callback)
    }

    override fun unregisterFrameCallback(callback: FrameCallback) {
        callbacks.remove(callback)
    }
}
