#ifndef VI_SLAM_VINS_MONO_ADAPTER_HPP
#define VI_SLAM_VINS_MONO_ADAPTER_HPP

/**
 * @file vins_mono_adapter.hpp
 * @brief VINS-Mono framework adapter for VI-SLAM
 */

#include "slam/i_slam_framework.hpp"
#include <atomic>
#include <memory>
#include <mutex>
#include <deque>

namespace vi_slam {

// Forward declaration of VINS-Mono Estimator
class VINSMonoEstimator;

/**
 * @brief VINS-Mono framework adapter for VI-SLAM
 *
 * Provides an adapter interface for the VINS-Mono visual-inertial
 * odometry system. VINS-Mono uses feature-based tracking with
 * tightly-coupled IMU integration.
 *
 * Key features:
 * - Monocular visual-inertial odometry
 * - Sliding window optimization
 * - Loop closure detection
 * - Real-time performance on mobile platforms
 *
 * @see https://github.com/HKUST-Aerial-Robotics/VINS-Mono
 */
class VINSMonoAdapter : public ISLAMFramework {
public:
    VINSMonoAdapter();
    ~VINSMonoAdapter() override;

    // ISLAMFramework interface implementation
    bool initialize(const std::string& configPath) override;
    bool loadCalibration(const std::string& calibPath) override;

    void processImage(const cv::Mat& image, int64_t timestampNs) override;
    void processIMU(const IMUSample& imu) override;

    bool getPose(Pose6DoF& pose) const override;
    TrackingStatus getStatus() const override;
    std::vector<MapPoint> getMapPoints() const override;

    void reset() override;
    void shutdown() override;

private:
    // VINS-Mono estimator instance
    std::unique_ptr<VINSMonoEstimator> estimator_;

    // State management
    std::atomic<TrackingStatus> status_;
    mutable std::mutex statusMutex_;

    // Latest pose
    mutable Pose6DoF latestPose_;
    mutable std::mutex poseMutex_;

    // IMU buffer for initialization
    std::deque<IMUSample> imuBuffer_;
    mutable std::mutex imuMutex_;

    // Configuration
    std::string configPath_;
    std::string calibPath_;
    std::atomic<bool> initialized_;

    // Helper methods
    bool loadConfiguration(const std::string& configPath);
    bool loadCalibrationData(const std::string& calibPath);
    void updateStatus(TrackingStatus newStatus);
    void updatePose(const Pose6DoF& pose);
    void processIMUQueue();
};

}  // namespace vi_slam

#endif  // VI_SLAM_VINS_MONO_ADAPTER_HPP
