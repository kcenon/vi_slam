package com.vi.slam.android.recorder

import android.content.Context
import android.os.Build
import android.os.SystemClock
import android.util.Log
import android.view.Surface
import com.google.gson.GsonBuilder
import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.sensor.IMUSample
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/** Only publishes metadata.json after the MP4, both timelines and calibration are complete. */
class LocalRecorder internal constructor(
    private val context: Context,
    private val createVideo: (File, RecorderConfig) -> VideoOutput
) : IRecorder {
    constructor(context: Context) : this(context, ::SurfaceVideoEncoder)

    companion object {
        private const val TAG = "LocalRecorder"
        private const val IMU_CSV_FILENAME = "imu_data.csv"
        private const val VIDEO_FILENAME = "video.mp4"
        private const val METADATA_FILENAME = "metadata.json"
        const val CALIBRATION_FILENAME = "calibration.yaml"

        fun recordingsDirectory(context: Context): File =
            checkNotNull(context.getExternalFilesDir("recordings")) { "External storage is unavailable" }
    }

    private val sessionStateManager = SessionStateManager(context)
    @Volatile private var state = RecorderState.UNINITIALIZED
    private var config: RecorderConfig? = null
    private lateinit var recording: RecordingInfo
    private var video: VideoOutput? = null
    private var imu: ImuWriter? = null
    private val captures = mutableListOf<FrameTiming>()
    private var writeFailure: Exception? = null
    private var sensorMinusVideoNs = 0L
    private var startedMs = 0L

    override val inputSurface: Surface get() = checkNotNull(video).surface
    override fun isEnabled() = state == RecorderState.RECORDING

    @Synchronized
    override fun initialize(config: RecorderConfig): Result<Unit> = runCatching {
        check(state == RecorderState.UNINITIALIZED || state == RecorderState.IDLE || state == RecorderState.ERROR) {
            "Cannot initialize while in $state state"
        }
        require(config.outputDirectory.isDirectory && config.outputDirectory.canWrite()) {
            "Output directory must exist and be writable"
        }
        this.config = config
        state = RecorderState.IDLE
    }

    @Synchronized
    override fun startRecording(): Result<RecordingInfo> {
        if (state != RecorderState.IDLE) return Result.failure(IllegalStateException("Cannot start from $state"))
        state = RecorderState.STARTING
        return runCatching {
            val settings = checkNotNull(config)
            val calibration = File(context.filesDir, CALIBRATION_FILENAME)
            check(calibration.length() > 0) { "Complete camera calibration and enter the mount height first" }
            val start = System.currentTimeMillis()
            val id = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date(start))
            val folder = File(settings.outputDirectory, "recording_$id")
            check(folder.mkdir()) { "Cannot create a new session at $folder" }
            recording = RecordingInfo(id, start, folder.path, settings)
            startedMs = SystemClock.elapsedRealtime()
            captures.clear()
            writeFailure = null
            calibration.copyTo(File(folder, CALIBRATION_FILENAME))
            imu = ImuWriter(File(folder, IMU_CSV_FILENAME).bufferedWriter())
            video = createVideo(File(folder, VIDEO_FILENAME), settings)
            // Older Camera2 encoder outputs use MONOTONIC while REALTIME includes deep sleep.
            sensorMinusVideoNs = if (Build.VERSION.SDK_INT < 33 && settings.cameraInfo.timestampSource == "REALTIME") {
                SystemClock.elapsedRealtimeNanos() - System.nanoTime()
            } else 0L
            checkpoint()
            state = RecorderState.RECORDING
            recording
        }.onFailure {
            state = RecorderState.ERROR
            runCatching { video?.finish() }
            runCatching { imu?.close() }
            video = null
            imu = null
        }
    }

    @Synchronized
    override fun onImuSample(sample: IMUSample) {
        if (!isEnabled() || writeFailure != null) return
        try {
            imu?.add(sample)
        } catch (e: Exception) {
            writeFailure = e
        }
    }

    @Synchronized
    override fun onFrame(frame: FrameTiming) {
        if (!isEnabled()) return
        captures.add(frame)
        if (captures.size % 100 == 0) checkpoint()
    }

    private fun checkpoint() {
        sessionStateManager.saveSessionState(
            recording.recordingId, recording.startTime, recording.outputPath,
            captures.size.toLong(), imu?.count ?: 0L
        )
    }

    @Synchronized
    override fun stopRecording(): Result<RecordingSummary> {
        if (!isEnabled()) return Result.failure(IllegalStateException("Cannot stop from $state"))
        state = RecorderState.STOPPING
        val folder = File(recording.outputPath)
        val duration = SystemClock.elapsedRealtime() - startedMs
        val encoder = checkNotNull(video)
        val samples = checkNotNull(imu)
        val result = runCatching {
            val times = samples.use { encoder.finish() }
            writeFailure?.let { throw it }
            val frames = matchFrames(captures, times, sensorMinusVideoNs)
            val videoFile = File(folder, VIDEO_FILENAME)
            check(videoFile.length() > 0) { "Empty video file" }
            check(samples.count > 0) { "Recording contains no IMU data" }
            val framesFile = File(folder, "frames.csv")
            writeFrames(framesFile, frames)
            val imuFile = File(folder, IMU_CSV_FILENAME)
            val outputs = mutableListOf(videoFile.path, framesFile.path, imuFile.path, File(folder, CALIBRATION_FILENAME).path)
            val metadata = if (recording.config.enableMetadata) {
                publishMetadata(folder, duration, frames, samples, encoder).also { outputs.add(it) }
            } else null
            sessionStateManager.removeSessionState(recording.recordingId)
            RecordingSummary(
                recording.recordingId, true, frames.size.toLong(), samples.count,
                duration, outputs, videoFile.path, imuFile.path, metadata
            )
        }
        captures.clear()
        video = null
        imu = null
        state = if (result.isSuccess) RecorderState.IDLE else RecorderState.ERROR
        return result
    }

    private fun publishMetadata(
        folder: File, duration: Long, frames: List<FrameTiming>, samples: ImuWriter, encoder: VideoOutput
    ): String {
        val settings = recording.config
        val camera = settings.cameraInfo
        val encoderDrops = captures.size - frames.size
        val metadata = mapOf(
            "recording_id" to recording.recordingId,
            "start_time" to recording.startTime,
            "duration_ms" to duration,
            "frame_count" to frames.size,
            "dropped_frames" to estimateDrops(captures, settings.videoFps) + encoderDrops,
            "encoder_drops" to encoderDrops,
            "missing_optics" to frames.count { it.exposureNs == null || it.rollingSkewNs == null },
            "over_exposure_limit" to frames.count { (it.exposureNs ?: 0) > FrameTiming.MAX_EXPOSURE_NS },
            "imu_sample_count" to samples.count,
            "imu_rejected" to samples.rejected,
            "device" to mapOf(
                "manufacturer" to Build.MANUFACTURER, "model" to Build.MODEL,
                "android_version" to Build.VERSION.RELEASE, "sdk_int" to Build.VERSION.SDK_INT
            ),
            "camera" to mapOf(
                "width" to settings.videoWidth, "height" to settings.videoHeight,
                "fps" to settings.videoFps, "bitrate" to settings.videoBitrate,
                "format" to settings.videoFormat.name, "encoder" to encoder.name,
                "hardware_encoder" to encoder.hardwareAccelerated,
                "SENSOR_INFO_TIMESTAMP_SOURCE" to camera.timestampSource,
                "INFO_SUPPORTED_HARDWARE_LEVEL" to camera.hardwareLevel,
                "antibanding_60hz" to camera.antibanding60Hz,
                "exposure_priority_supported" to camera.exposurePriority
            ),
            "output_files" to mapOf(
                "video" to VIDEO_FILENAME, "imu" to IMU_CSV_FILENAME, "frames" to "frames.csv",
                "calibration" to CALIBRATION_FILENAME, "metadata" to METADATA_FILENAME
            )
        )
        val file = File(folder, METADATA_FILENAME)
        val pending = File(folder, "metadata.tmp")
        pending.writeText(GsonBuilder().setPrettyPrinting().create().toJson(metadata))
        check(pending.renameTo(file)) { "Failed to publish recording metadata" }
        return file.path
    }

    override fun listRecoverableSessions(): List<RecoverableSession> {
        return try {
            val incompleteSessions = sessionStateManager.listIncompleteSession()

            // Filter sessions that still have output directories
            incompleteSessions.filter { session ->
                val sessionDir = File(session.outputPath)
                sessionDir.exists() && sessionDir.isDirectory
            }
        } catch (e: Exception) {
            Log.e(TAG, "Failed to list recoverable sessions", e)
            emptyList()
        }
    }

    override fun recoverSession(sessionId: String): Result<RecoveryResult> {
        return try {
            Log.d(TAG, "Attempting to recover session: $sessionId")

            // Get session state
            val sessionState = sessionStateManager.getSessionState(sessionId)
                ?: return Result.failure(
                    IllegalArgumentException("Session not found: $sessionId")
                )

            val sessionDir = File(sessionState.outputPath)
            if (!sessionDir.exists() || !sessionDir.isDirectory) {
                return Result.failure(
                    IllegalStateException("Session directory not found: ${sessionState.outputPath}")
                )
            }

            // Recover IMU CSV data
            val imuFile = File(sessionDir, IMU_CSV_FILENAME)
            val imuRecovered: Boolean
            val recoveredImuCount: Long

            if (imuFile.exists()) {
                Log.d(TAG, "Recovering IMU CSV: ${imuFile.absolutePath}")
                val csvResult = CsvRecovery.validateAndRepair(imuFile)

                imuRecovered = csvResult.success
                recoveredImuCount = csvResult.validLines - 1  // Subtract header line

                if (csvResult.success) {
                    Log.i(TAG, "IMU CSV recovery successful: $recoveredImuCount samples")
                } else {
                    Log.w(TAG, "IMU CSV recovery failed: ${csvResult.errorMessage}")
                }
            } else {
                Log.w(TAG, "IMU CSV file not found, skipping recovery")
                imuRecovered = false
                recoveredImuCount = 0
            }

            // Recover MP4 video
            val videoFile = File(sessionDir, VIDEO_FILENAME)
            val videoRecovered: Boolean
            val recoveredFrameCount: Long
            val recoveredDurationMs: Long

            if (videoFile.exists()) {
                Log.d(TAG, "Recovering MP4 video: ${videoFile.absolutePath}")
                val mp4Result = Mp4Recovery.recoverMp4(videoFile)

                videoRecovered = mp4Result.playable
                recoveredFrameCount = mp4Result.estimatedFrameCount
                recoveredDurationMs = mp4Result.durationMs

                if (mp4Result.playable) {
                    Log.i(TAG, "MP4 video is playable: $recoveredFrameCount frames, ${recoveredDurationMs}ms")
                } else {
                    Log.w(TAG, "MP4 video is not playable: ${mp4Result.errorMessage}")
                }
            } else {
                Log.w(TAG, "MP4 video file not found, skipping recovery")
                videoRecovered = false
                recoveredFrameCount = 0
                recoveredDurationMs = 0
            }

            // Generate recovery metadata
            val metadataFile = generateRecoveryMetadata(
                sessionDir = sessionDir,
                recordingId = sessionId,
                startTime = sessionState.startTime,
                estimatedDurationMs = System.currentTimeMillis() - sessionState.startTime,
                recoveredFrameCount = recoveredFrameCount,
                recoveredImuCount = recoveredImuCount,
                videoRecovered = videoRecovered,
                imuRecovered = imuRecovered,
                recoveryTimestamp = System.currentTimeMillis()
            )

            // Collect output files
            val outputFiles = mutableListOf<String>()
            if (videoRecovered && videoFile.exists()) {
                outputFiles.add(videoFile.absolutePath)
            }
            if (imuRecovered && imuFile.exists()) {
                outputFiles.add(imuFile.absolutePath)
            }
            if (metadataFile != null) {
                outputFiles.add(metadataFile)
            }

            // Create recovery result
            val result = RecoveryResult(
                recordingId = sessionId,
                success = imuRecovered || videoRecovered,
                recoveredFrameCount = recoveredFrameCount,
                recoveredImuCount = recoveredImuCount,
                videoRecovered = videoRecovered,
                imuRecovered = imuRecovered,
                metadataGenerated = metadataFile != null,
                outputFiles = outputFiles,
                videoFile = if (videoRecovered) videoFile.absolutePath else null,
                imuFile = if (imuRecovered) imuFile.absolutePath else null,
                metadataFile = metadataFile,
                errorMessage = if (imuRecovered || videoRecovered) null else "No data could be recovered"
            )

            // Remove session state after successful recovery
            if (result.success) {
                sessionStateManager.removeSessionState(sessionId)
                Log.i(TAG, "Session recovery completed: $sessionId")
            } else {
                Log.w(TAG, "Session recovery failed: $sessionId")
            }

            Result.success(result)
        } catch (e: Exception) {
            Log.e(TAG, "Failed to recover session: $sessionId", e)
            Result.failure(e)
        }
    }

    /**
     * Generate metadata.json file for a recovered recording session.
     *
     * Similar to generateMetadata() but includes recovery-specific information:
     * - Recovery timestamp
     * - Recovery status for video and IMU
     * - Estimated vs recovered counts
     * - Recovery warnings
     *
     * @param sessionDir Session output directory
     * @param recordingId Unique recording identifier
     * @param startTime Recording start timestamp in milliseconds
     * @param estimatedDurationMs Estimated recording duration (from interrupted time)
     * @param recoveredFrameCount Number of frames recovered
     * @param recoveredImuCount Number of IMU samples recovered
     * @param videoRecovered Whether video was successfully recovered
     * @param imuRecovered Whether IMU data was successfully recovered
     * @param recoveryTimestamp Timestamp of recovery operation
     * @return Absolute path to generated metadata.json file, or null on failure
     */
    private fun generateRecoveryMetadata(
        sessionDir: File,
        recordingId: String,
        startTime: Long,
        estimatedDurationMs: Long,
        recoveredFrameCount: Long,
        recoveredImuCount: Long,
        videoRecovered: Boolean,
        imuRecovered: Boolean,
        recoveryTimestamp: Long
    ): String? {
        return try {
            val metadataFile = File(sessionDir, METADATA_FILENAME)

            // Build metadata structure with recovery info
            val metadata = mapOf(
                "recording_id" to recordingId,
                "start_time" to startTime,
                "estimated_duration_ms" to estimatedDurationMs,
                "recovered_frame_count" to recoveredFrameCount,
                "recovered_imu_count" to recoveredImuCount,
                "recovered" to true,
                "recovery_timestamp" to recoveryTimestamp,
                "recovery_status" to mapOf(
                    "video_recovered" to videoRecovered,
                    "imu_recovered" to imuRecovered
                ),
                "device" to mapOf(
                    "manufacturer" to Build.MANUFACTURER,
                    "model" to Build.MODEL,
                    "android_version" to Build.VERSION.RELEASE,
                    "sdk_int" to Build.VERSION.SDK_INT
                ),
                "output_files" to mapOf(
                    "video" to if (videoRecovered) VIDEO_FILENAME else "N/A (recovery failed)",
                    "imu" to if (imuRecovered) IMU_CSV_FILENAME else "N/A (recovery failed)",
                    "metadata" to METADATA_FILENAME
                ),
                "warnings" to buildList {
                    if (!videoRecovered) {
                        add("Video file could not be recovered or is corrupt")
                    }
                    if (!imuRecovered) {
                        add("IMU CSV data could not be recovered or is corrupt")
                    }
                }
            )

            // Write JSON to file
            val gson = GsonBuilder().setPrettyPrinting().create()
            val jsonString = gson.toJson(metadata)

            metadataFile.writeText(jsonString)

            Log.d(TAG, "Recovery metadata generated: ${metadataFile.absolutePath}")
            metadataFile.absolutePath
        } catch (e: Exception) {
            Log.e(TAG, "Failed to generate recovery metadata", e)
            null
        }
    }
}
