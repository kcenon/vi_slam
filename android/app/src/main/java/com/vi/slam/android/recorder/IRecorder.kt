package com.vi.slam.android.recorder

import android.view.Surface
import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.sensor.IMUSample

/** Records raw sensor callbacks and camera results independently of synchronization windows. */
interface IRecorder {
    /** Valid from startRecording until the camera has detached and stopRecording is called. */
    val inputSurface: Surface
    fun onFrame(frame: FrameTiming)
    fun onImuSample(sample: IMUSample)

    /**
     * Initialize the recorder with configuration.
     *
     * Prepares the recorder for recording sessions. Must be called before startRecording().
     * Validates configuration, checks output directory permissions, and prepares
     * necessary resources (codecs, file writers, etc.).
     *
     * @param config Recorder configuration
     * @return Success or failure with error details
     */
    fun initialize(config: RecorderConfig): Result<Unit>

    /**
     * Start a new recording session.
     *
     * Creates output directory, opens video encoder and IMU file writer,
     * and begins accepting sensor events.
     *
     * Prerequisites:
     * - initialize() must have been called successfully
     * - No recording session currently active
     *
     * @return RecordingInfo with session metadata, or failure if cannot start
     */
    fun startRecording(): Result<RecordingInfo>

    /**
     * Stop the current recording session.
     *
     * Finalizes video file, closes IMU writer, generates metadata JSON,
     * and returns summary statistics.
     *
     * This method ensures all buffered data is flushed to disk and files
     * are properly closed. After this call, the recorder returns to idle
     * state and can start a new recording session.
     *
     * @return RecordingSummary with statistics and output file paths,
     *         or failure if stop operation fails
     */
    fun stopRecording(): Result<RecordingSummary>

    fun isEnabled(): Boolean

    /**
     * List all recoverable recording sessions.
     *
     * Scans for incomplete recording sessions from previous runs that can be recovered.
     * A session is considered recoverable if:
     * - State tracking data exists
     * - Recording was not properly stopped
     * - Output files are present in the session directory
     *
     * @return List of recoverable sessions (empty if none found)
     */
    fun listRecoverableSessions(): List<RecoverableSession>

    /**
     * Recover an interrupted recording session.
     *
     * Attempts to salvage data from a recording session that was interrupted due to:
     * - App crashes
     * - System kills (low memory)
     * - Unexpected device shutdown
     * - Force stop by user
     *
     * Recovery operations:
     * - Validate and repair IMU CSV data
     * - Attempt to finalize MP4 video file (or extract raw frames)
     * - Generate metadata with recovery info
     *
     * @param sessionId Recording ID of the session to recover
     * @return RecoveryResult with recovery statistics and output files,
     *         or failure if recovery is not possible
     */
    fun recoverSession(sessionId: String): Result<RecoveryResult>
}
