package com.vi.slam.android.recorder

import android.content.Context
import android.view.Surface
import androidx.test.core.app.ApplicationProvider
import com.google.gson.JsonParser
import com.vi.slam.android.camera.CameraInfo
import com.vi.slam.android.camera.FrameTiming
import com.vi.slam.android.data.SessionRepository
import com.vi.slam.android.sensor.IMUSample
import com.vi.slam.android.sensor.SensorType
import kotlinx.coroutines.test.runTest
import org.junit.Assert.*
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import org.junit.runner.RunWith
import org.mockito.kotlin.mock
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import java.io.File

@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class LocalRecorderTest {
    @get:Rule val tempFolder = TemporaryFolder()
    private lateinit var context: Context
    private lateinit var recorder: LocalRecorder
    private lateinit var outputDir: File
    private lateinit var config: RecorderConfig
    private lateinit var calibration: File
    private val timestamps = mutableListOf<Long>()
    private var nonemptyVideo = true

    @Before
    fun setUp() {
        context = ApplicationProvider.getApplicationContext()
        outputDir = LocalRecorder.recordingsDirectory(context)
        calibration = File(context.filesDir, LocalRecorder.CALIBRATION_FILENAME).apply { writeText("H_cam: 1.2") }
        config = RecorderConfig(outputDir, cameraInfo = CameraInfo("REALTIME", "LIMITED"))
        recorder = LocalRecorder(context) { file, _ ->
            object : VideoOutput {
                override val surface: Surface = mock()
                override val name = "test.encoder"
                override val hardwareAccelerated = true
                override fun finish(): List<Long> {
                    if (nonemptyVideo) file.writeBytes(byteArrayOf(1))
                    return timestamps
                }
            }
        }
    }

    private fun start(): File {
        recorder.initialize(config).getOrThrow()
        return File(recorder.startRecording().getOrThrow().outputPath)
    }

    private fun emitFrame(index: Int, encoded: Boolean = true) {
        val ns = 1_000_000_000L + index * 33_333_333L
        recorder.onFrame(FrameTiming(ns, 10_000_001L, 7_000_000L))
        if (encoded) timestamps.add(ns / 1000)
    }

    private fun sample(ns: Long, type: SensorType = SensorType.ACCELEROMETER) =
        IMUSample(ns, type, 0.1f, 0.2f, 0.3f)

    @Test
    fun recordsFiveFilesAndReloadsSessionHistory() = runTest {
        val folder = start()
        assertTrue(folder.name.matches(Regex("recording_[0-9]{8}_[0-9]{6}")))
        assertEquals(outputDir, folder.parentFile)
        assertTrue(recorder.isEnabled())
        assertFalse(folder.resolve("metadata.json").exists())
        assertNotNull(recorder.inputSurface)
        repeat(10) { emitFrame(it) }
        repeat(50) { recorder.onImuSample(sample(1_000_000_000L + it * 5_000_000L)) }
        val summary = recorder.stopRecording().getOrThrow()
        assertTrue(summary.success)
        assertEquals(10, summary.frameCount)
        assertEquals(50, summary.imuSampleCount)
        assertEquals(5, summary.outputFiles.size)
        assertEquals(calibration.readText(), folder.resolve("calibration.yaml").readText())
        assertTrue(summary.outputFiles.all { File(it).length() > 0 })
        assertFalse(recorder.isEnabled())
        assertTrue(recorder.listRecoverableSessions().isEmpty())
        val metadata = JsonParser().parse(File(summary.metadataFile!!).readText()).asJsonObject
        val camera = metadata["camera"].asJsonObject
        assertEquals("REALTIME", camera["SENSOR_INFO_TIMESTAMP_SOURCE"].asString)
        assertEquals("LIMITED", camera["INFO_SUPPORTED_HARDWARE_LEVEL"].asString)
        assertEquals(1280, camera["width"].asInt)
        assertEquals(720, camera["height"].asInt)
        assertEquals(30, camera["fps"].asInt)
        assertTrue(camera["bitrate"].asInt in 15_000_000..20_000_000)
        val repo = SessionRepository(context)
        repo.loadSessions()
        val session = checkNotNull(repo.getSession(folder.name))
        assertEquals(10, session.frameCount)
        assertEquals(50, session.imuSampleCount)
        assertEquals(summary.durationMs, session.duration)
        assertEquals(folder.path, session.dataPath)
    }

    @Test
    fun matchesEncodedFramesAcrossDropsAndKeepsSensorNanoseconds() {
        val folder = start()
        emitFrame(0)
        emitFrame(1, encoded = false)
        emitFrame(2)
        recorder.onImuSample(sample(1))
        val summary = recorder.stopRecording().getOrThrow()
        assertEquals(2, summary.frameCount)
        assertEquals(listOf(
            "frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns",
            "0,1000000000,1005000000,10000001,7000000",
            "1,1066666666,1071666666,10000001,7000000"
        ), folder.resolve("frames.csv").readLines())
        val metadata = JsonParser().parse(File(summary.metadataFile!!).readText()).asJsonObject
        assertEquals(1, metadata["dropped_frames"].asInt)
        assertEquals(1, metadata["encoder_drops"].asInt)
    }

    @Test
    fun ordersInterleavedBatchesAndDeduplicatesPerSensor() {
        val folder = start()
        emitFrame(0)
        val events = listOf(sample(10), sample(20), sample(10, SensorType.GYROSCOPE), sample(15))
        repeat(3) { events.forEach(recorder::onImuSample) }
        recorder.onImuSample(sample(500_000_000))
        recorder.onImuSample(sample(9))
        val summary = recorder.stopRecording().getOrThrow()
        assertEquals(5, summary.imuSampleCount)
        assertEquals(listOf(
            "timestamp_ns,sensor_type,x,y,z",
            "10,accel,0.1,0.2,0.3",
            "10,gyro,0.1,0.2,0.3",
            "15,accel,0.1,0.2,0.3",
            "20,accel,0.1,0.2,0.3",
            "500000000,accel,0.1,0.2,0.3"
        ), folder.resolve("imu_data.csv").readLines())
        assertEquals(9, JsonParser().parse(folder.resolve("metadata.json").readText()).asJsonObject["imu_rejected"].asInt)
    }

    @Test
    fun neverPublishesAnEmptyVideo() {
        val folder = start()
        emitFrame(0)
        recorder.onImuSample(sample(1))
        nonemptyVideo = false
        assertTrue(recorder.stopRecording().isFailure)
        assertFalse(folder.resolve("metadata.json").exists())
        assertEquals(1, recorder.listRecoverableSessions().size)
    }

    @Test
    fun ignoresCallbacksOutsideRecordingAndRejectsMissingSensorData() {
        recorder.onImuSample(sample(0))
        val folder = start()
        emitFrame(0)
        assertTrue(recorder.stopRecording().isFailure)
        recorder.onImuSample(sample(1))
        assertEquals(listOf("timestamp_ns,sensor_type,x,y,z"), folder.resolve("imu_data.csv").readLines())
    }

    @Test
    fun missingCalibrationPreventsStarting() {
        calibration.delete()
        recorder.initialize(config).getOrThrow()
        assertTrue(recorder.startRecording().isFailure)
        assertFalse(recorder.isEnabled())
        assertTrue(outputDir.listFiles().isNullOrEmpty())
    }

    @Test
    fun encoderFailureNeverStartsAnImuOnlySession() {
        val failed = LocalRecorder(context) { _, _ -> error("No codec") }
        failed.initialize(config).getOrThrow()
        assertEquals("No codec", failed.startRecording().exceptionOrNull()?.message)
        assertFalse(failed.isEnabled())
        assertTrue(failed.listRecoverableSessions().isEmpty())
    }

    @Test
    fun rejectsVideoWithoutMatchingMetadata() {
        val folder = start()
        emitFrame(0)
        timestamps.add(1_100_000L)
        recorder.onImuSample(sample(1))
        assertTrue(recorder.stopRecording().isFailure)
        assertFalse(folder.resolve("metadata.json").exists())
    }

    @Test
    fun preservesUnknownOpticsAndRecordsOverruns() {
        val folder = start()
        recorder.onFrame(FrameTiming(10_000_000, null, null))
        recorder.onFrame(FrameTiming(43_333_333, 20_000_000, 0))
        timestamps.addAll(listOf(10_000, 43_333))
        recorder.onImuSample(sample(1))
        recorder.stopRecording().getOrThrow()
        assertEquals("0,10000000,,,", folder.resolve("frames.csv").readLines()[1])
        val data = JsonParser().parse(folder.resolve("metadata.json").readText()).asJsonObject
        assertEquals(1, data["missing_optics"].asInt)
        assertEquals(1, data["over_exposure_limit"].asInt)
    }

    @Test
    fun rejectsInvalidStateTransitionsAndReturnsToIdle() {
        assertFalse(recorder.isEnabled())
        assertTrue(recorder.startRecording().isFailure)
        recorder.initialize(config).getOrThrow()
        assertTrue(recorder.stopRecording().isFailure)
        start()
        assertTrue(recorder.initialize(config).isFailure)
        assertTrue(recorder.startRecording().isFailure)
        emitFrame(0)
        recorder.onImuSample(sample(1))
        recorder.stopRecording().getOrThrow()
        assertFalse(recorder.isEnabled())
        assertTrue(recorder.stopRecording().isFailure)
        recorder.initialize(config).getOrThrow()
    }

    @Test
    fun adjustsLegacyClockOriginWithoutChangingCaptureTimes() {
        val capture = FrameTiming(5_033_333_333, 100, 20)
        assertEquals(listOf(capture), matchFrames(listOf(capture), listOf(33_333), 5_000_000_000))
    }

    @Test
    fun testRecorderConfig_validation() {
        // These should be validated by RecorderConfig's init block
        try {
            RecorderConfig(
                outputDirectory = outputDir,
                maxDurationMs = -1  // Invalid: negative duration
            )
            fail("Should throw exception for negative max duration")
        } catch (e: IllegalArgumentException) {
            assertTrue("Exception message should mention duration",
                e.message?.contains("duration", ignoreCase = true) == true)
        }

        try {
            RecorderConfig(
                outputDirectory = outputDir,
                videoWidth = 0  // Invalid: zero width
            )
            fail("Should throw exception for zero video width")
        } catch (e: IllegalArgumentException) {
            assertTrue("Exception message should mention dimensions",
                e.message?.contains("dimensions", ignoreCase = true) == true)
        }

        try {
            RecorderConfig(
                outputDirectory = outputDir,
                videoFps = 0  // Invalid: zero FPS
            )
            fail("Should throw exception for zero FPS")
        } catch (e: IllegalArgumentException) {
            assertTrue("Exception message should mention FPS",
                e.message?.contains("FPS", ignoreCase = true) == true)
        }

        try {
            RecorderConfig(
                outputDirectory = outputDir,
                videoBitrate = -1  // Invalid: negative bitrate
            )
            fail("Should throw exception for negative bitrate")
        } catch (e: IllegalArgumentException) {
            assertTrue("Exception message should mention bitrate",
                e.message?.contains("bitrate", ignoreCase = true) == true)
        }
    }
    @Test(expected = IllegalArgumentException::class)
    fun rejectsMissingDirectory() {
        config.copy(outputDirectory = tempFolder.root.resolve("missing"))
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsReadOnlyDirectory() {
        val dir = tempFolder.newFolder("readonly")
        dir.setWritable(false)
        try {
            config.copy(outputDirectory = dir)
        } finally {
            dir.setWritable(true)
        }
    }
}
