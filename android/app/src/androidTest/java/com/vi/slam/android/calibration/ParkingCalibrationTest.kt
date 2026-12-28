package com.vi.slam.android.calibration

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.*
import org.junit.Test
import org.junit.runner.RunWith
import org.opencv.android.OpenCVLoader
import org.opencv.core.Point
import org.yaml.snakeyaml.Yaml
import java.io.File
import kotlin.math.cos
import kotlin.math.sin

@RunWith(AndroidJUnit4::class)
class ParkingCalibrationTest {
    @Test
    fun calibratesProjectedBoardsAndExportsInitialGeometry() {
        assertTrue(OpenCVLoader.initLocal())
        val calibrator = IntrinsicCalibrator()
        calibrator.startIntrinsicCalibration(IntrinsicCalibConfig(targetSize = TargetSize(9, 6, 0.025))).getOrThrow()
        val blank = ByteArray(1280 * 720)
        assertFalse(calibrator.captureCalibrationImage(blank, 1280, 720).getOrThrow().cornersDetected)
        for (i in 0 until 20) {
            val view = projectedBoard(i)
            val capture = calibrator.captureCalibrationImage(view, 1280, 720).getOrThrow()
            assertTrue("Missing board $i", capture.cornersDetected)
            assertEquals(54, capture.cornerPoints?.size)
        }
        val result = calibrator.finishIntrinsicCalibration().getOrThrow()
        assertEquals(20, result.captureCount)
        assertTrue(result.reprojectionError < 0.5)
        assertEquals(900.0, result.fx, 15.0)
        assertEquals(900.0, result.fy, 15.0)
        assertEquals(640.0, result.cx, 10.0)
        assertEquals(360.0, result.cy, 10.0)
        val context = ApplicationProvider.getApplicationContext<android.content.Context>()
        val file = File(context.cacheDir, "projected-board.yaml")
        CalibrationExporter().exportParkingCalibration(result, 1.25, file)
        val parsed = Yaml().load<Map<String, Any>>(file.readText())
        assertEquals(1.25, parsed["H_cam"])
        assertEquals(4, (parsed["T_cam_imu"] as List<*>).size)
        assertEquals("initial_identity", parsed["extrinsics_status"])
        val camera = parsed["cam0"] as Map<*, *>
        assertEquals(listOf(1280, 720), camera["resolution"])
        assertEquals(result.distortionCoeffs.toList(), camera["distortion_coeffs"])
        assertEquals(result.reprojectionError, camera["reprojection_error"])
    }

    private fun projectedBoard(i: Int): ByteArray {
        // Project the checkerboard square corners through a known pinhole camera.
        val yaw = (i % 5 - 2) * 0.19
        val pitch = (i / 5 - 1.5) * 0.22
        fun project(x: Double, y: Double): Point {
            val rx = cos(yaw) * x + sin(yaw) * sin(pitch) * y + (i % 3 - 1) * 0.09
            val ry = cos(pitch) * y + (i % 4 - 1.5) * 0.035
            val rz = -sin(yaw) * x + cos(yaw) * sin(pitch) * y + 0.52 + (i % 6) * 0.035
            return Point(640 + 900 * rx / rz, 360 + 900 * ry / rz)
        }
        val board = Bitmap.createBitmap(1280, 720, Bitmap.Config.ARGB_8888)
        val canvas = Canvas(board)
        canvas.drawColor(Color.WHITE)
        val black = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.BLACK }
        for (row in 0..6) for (col in 0..9) {
            if ((row + col) % 2 != 0) continue
            val x = (col - 5) * 0.025
            val y = (row - 3.5) * 0.025
            val path = Path()
            project(x, y).also { path.moveTo(it.x.toFloat(), it.y.toFloat()) }
            project(x + 0.025, y).also { path.lineTo(it.x.toFloat(), it.y.toFloat()) }
            project(x + 0.025, y + 0.025).also { path.lineTo(it.x.toFloat(), it.y.toFloat()) }
            project(x, y + 0.025).also { path.lineTo(it.x.toFloat(), it.y.toFloat()) }
            path.close()
            canvas.drawPath(path, black)
        }
        val pixels = IntArray(1280 * 720)
        board.getPixels(pixels, 0, 1280, 0, 0, 1280, 720)
        board.recycle()
        return ByteArray(pixels.size) { pixels[it].toByte() }
    }
}
