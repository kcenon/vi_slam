#pragma once

#include "common/types.hpp"
#include <filesystem>
#include <opencv2/videoio.hpp>
#include <optional>
#include <vector>

namespace vi_slam::offline {

struct FrameTiming {
    int64_t startNs;
    std::optional<int64_t> midNs;
    std::optional<int64_t> exposureNs;
    std::optional<int64_t> rollingSkewNs;

    // EuRoC timestamps and LIMITED devices without exposure metadata.
    int64_t timestampNs() const { return midNs.value_or(startNs); }
};

struct SensorReading {
    int64_t timestampNs;
    Eigen::Vector3d value;
};

struct SessionInfo {
    bool euroc = false;
    double fps = 0;
    cv::Size resolution;
    std::string timestampSource;
    std::string hardwareLevel;
    std::optional<double> reprojectionErrorPx;
    std::optional<double> cameraHeightM;
    int frameCount = 0;
    int droppedFrames = 0;
    int encoderDrops = 0;
    int imuSampleCount = 0;
    int imuRejected = 0;
    size_t imuReversals = 0;
};

// Keep timestamps and raw samples in file order. Decode one image at a time.
class OfflineSessionLoader {
public:
    explicit OfflineSessionLoader(const std::filesystem::path& directory);
    const SessionInfo& info() const { return info_; }
    const std::filesystem::path& calibrationPath() const { return calibration_; }
    const std::vector<FrameTiming>& frames() const { return frames_; }
    const std::vector<SensorReading>& accel() const { return accel_; }
    const std::vector<SensorReading>& gyro() const { return gyro_; }

    void rewind();
    bool readImage(cv::Mat& image);

    // The existing engine accepts six-axis samples. Pair only bracketed readings
    // on the gyro clock, without modifying the raw streams used for diagnostics.
    std::vector<IMUSample> imuForFrame(size_t index) const;

private:
    void loadAndroid(const std::filesystem::path& root);
    void loadEuroc(const std::filesystem::path& root);
    void pairImu();

    SessionInfo info_;
    std::filesystem::path calibration_;
    std::filesystem::path video_;
    std::vector<std::filesystem::path> images_;
    std::vector<FrameTiming> frames_;
    std::vector<SensorReading> accel_, gyro_;
    std::vector<IMUSample> paired_;
    cv::VideoCapture capture_;
    size_t nextImage_ = 0;
};

}  // namespace vi_slam::offline
