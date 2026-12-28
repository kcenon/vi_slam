package com.vi.slam.android.data

import android.content.Context
import com.google.gson.JsonParser
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.io.File

/**
 * Repository for managing recording sessions.
 * Provides CRUD operations for session metadata.
 */
class SessionRepository(private val context: Context) {

    private val _sessions = MutableStateFlow<List<Session>>(emptyList())
    val sessionsFlow: Flow<List<Session>> = _sessions.asStateFlow()

    /**
     * Load all sessions from storage.
     */
    suspend fun loadSessions() {
        val folders = context.getExternalFilesDir("recordings")?.listFiles().orEmpty()
        _sessions.value = folders.mapNotNull { folder ->
            val file = File(folder, "metadata.json")
            if (folder.isDirectory && file.isFile) {
                runCatching { parseMetadata(folder, file) }.getOrNull()
            } else null
        }.sortedByDescending { it.startTime }
    }

    /**
     * Add a new session.
     */
    suspend fun addSession(session: Session) {
        val currentSessions = _sessions.value.toMutableList()
        currentSessions.add(session)
        _sessions.value = currentSessions.sortedByDescending { it.startTime }
    }

    /**
     * Delete a session by ID.
     */
    suspend fun deleteSession(sessionId: String) {
        val session = _sessions.value.find { it.id == sessionId } ?: return

        // Delete session files
        val sessionDir = File(session.dataPath)
        if (sessionDir.exists()) {
            sessionDir.deleteRecursively()
        }

        // Update state
        val currentSessions = _sessions.value.toMutableList()
        currentSessions.removeIf { it.id == sessionId }
        _sessions.value = currentSessions
    }

    /**
     * Get session by ID.
     */
    fun getSession(sessionId: String): Session? {
        return _sessions.value.find { it.id == sessionId }
    }

    /**
     * Parse metadata file to create Session object.
     */
    private fun parseMetadata(sessionDir: File, metadataFile: File): Session {
        val metadata = metadataFile.reader().use { JsonParser().parse(it).asJsonObject }
        val id = sessionDir.name
        val startTime = metadata["start_time"].asLong
        val duration = (metadata["duration_ms"] ?: metadata["estimated_duration_ms"]).asLong
        val frameCount = (metadata["frame_count"] ?: metadata["recovered_frame_count"]).asInt
        val imuSampleCount = (metadata["imu_sample_count"] ?: metadata["recovered_imu_count"]).asInt
        val thumbnailPath = File(sessionDir, "thumbnail.jpg").let {
            if (it.exists()) it.absolutePath else null
        }

        // Calculate total file size
        val fileSize = sessionDir.walkTopDown()
            .filter { it.isFile }
            .map { it.length() }
            .sum()

        return Session(
            id = id,
            startTime = startTime,
            duration = duration,
            fileSize = fileSize,
            frameCount = frameCount,
            imuSampleCount = imuSampleCount,
            thumbnailPath = thumbnailPath,
            dataPath = sessionDir.absolutePath
        )
    }

    /**
     * Search sessions by keyword.
     */
    fun searchSessions(query: String): List<Session> {
        if (query.isBlank()) return _sessions.value

        return _sessions.value.filter { session ->
            session.id.contains(query, ignoreCase = true)
        }
    }

    /**
     * Sort sessions by different criteria.
     */
    fun sortSessions(sortBy: SortCriteria): List<Session> {
        return when (sortBy) {
            SortCriteria.DATE -> _sessions.value.sortedByDescending { it.startTime }
            SortCriteria.DURATION -> _sessions.value.sortedByDescending { it.duration }
            SortCriteria.SIZE -> _sessions.value.sortedByDescending { it.fileSize }
        }
    }
}

/**
 * Sort criteria for sessions.
 */
enum class SortCriteria {
    DATE,
    DURATION,
    SIZE
}
