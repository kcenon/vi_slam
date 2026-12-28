#pragma once

#include "offline/offline_session_loader.hpp"
#include <functional>
#include <string>

namespace vi_slam::offline {

struct Distribution {
    size_t count = 0;
    double minimum = 0;
    double p05 = 0;
    double p50 = 0;
    double p95 = 0;
    double maximum = 0;
};

struct SensorQuality {
    size_t samples = 0;
    size_t duplicates = 0;
    size_t reversals = 0;
    double hz = 0;
    double leadMs = 0;  // Positive if the first sample precedes the first image.
    double tailMs = 0;
    bool coversCamera() const { return samples >= 2 && leadMs >= 0 && tailMs >= 0; }
};

struct QualityReport {
    SessionInfo info;
    size_t frames = 0;
    size_t decoded = 0;
    size_t gapDrops = 0;
    size_t missingOptics = 0;
    size_t overExposureLimit = 0;
    size_t lowFeatureFrames = 0;
    double durationSec = 0;
    double effectiveFps = 0;
    double dropPercent = 0;
    double nominalShortfallPercent = 0;
    Distribution intervalsMs, jitterMs, exposureNs, rollingSkewNs;
    Distribution corners, edges;
    SensorQuality accel, gyro;
    bool countsMatch = false;
    bool clocksAligned = false;

    std::vector<std::string> failures() const;
    std::string verdict() const;
    std::string summary() const;
    void writeJson(const std::filesystem::path& path) const;
};

// Consume a newly opened or rewound loader. The callback receives matched frames only.
using FrameCallback = std::function<void(size_t, const cv::Mat&)>;
QualityReport analyzeSession(OfflineSessionLoader& loader, const FrameCallback& onFrame = {});

}  // namespace vi_slam::offline
