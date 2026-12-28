#pragma once

#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <random>
#include <stdexcept>

namespace vi_slam::testing {

class SessionFiles {
public:
    // Beyond 2^53 so lossy parsing through a double is detectable.
    static constexpr int64_t startNs = 1403636579763555585LL;
    std::filesystem::path root;

    SessionFiles() {
        root = std::filesystem::temp_directory_path() / ("vi_slam_" + std::to_string(std::random_device{}()));
        if (!std::filesystem::create_directory(root)) {
            throw std::runtime_error("Could not create session test directory");
        }
    }
    ~SessionFiles() {
        std::error_code error;
        std::filesystem::remove_all(root, error);
    }
    SessionFiles(const SessionFiles&) = delete;
    SessionFiles& operator=(const SessionFiles&) = delete;

    void writeEuroc() const {
        const auto mav = root / "mav0";
        std::filesystem::create_directories(mav / "cam0/data");
        std::filesystem::create_directories(mav / "imu0");
        std::filesystem::create_directories(mav / "state_groundtruth_estimate0");
        std::ofstream(mav / "cam0/sensor.yaml")
            << "rate_hz: 20\nresolution: [320, 240]\nintrinsics: [200, 200, 160, 120]\n";
        std::ofstream(mav / "imu0/sensor.yaml") << "rate_hz: 200\n";
        std::ofstream camera(mav / "cam0/data.csv");
        std::ofstream imu(mav / "imu0/data.csv");
        std::ofstream truth(mav / "state_groundtruth_estimate0/data.csv");
        camera << "#timestamp [ns],filename\r\n";
        imu << "#timestamp [ns],wx,wy,wz,ax,ay,az\r\n";
        truth << "#timestamp,p_x,p_y,p_z,q_w,q_x,q_y,q_z\r\n";
        for (int i = 0; i <= 20; ++i) {
            const auto ns = startNs + i * 5000000;
            imu << ns << ",1,2,3,4,5,6\r\n";
            if (i % 10 != 0) continue;
            const auto file = std::to_string(ns) + ".png";
            camera << ns << ',' << file << "\r\n";
            truth << ns << ',' << i << ",0,0,1,0,0,0\r\n";
            const cv::Mat image(240, 320, CV_8U, cv::Scalar(i));
            if (!cv::imwrite((mav / "cam0/data" / file).string(), image)) {
                throw std::runtime_error("Cannot write test frame");
            }
        }
    }
};

}  // namespace vi_slam::testing
