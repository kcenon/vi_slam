#include "e2e_test_fixture.hpp"
#include "../offline_fixture.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <Eigen/Core>
#include <Eigen/Geometry>

using namespace vi_slam;
using namespace vi_slam::testing;

// Compute Absolute Trajectory Error (ATE) RMSE
double computeATERMSE(const std::vector<vi_slam::Pose6DoF>& estimated,
                      const std::vector<vi_slam::Pose6DoF>& groundTruth) {
    if (estimated.size() != groundTruth.size() || estimated.empty()) {
        return -1.0;
    }

    double sumSquaredError = 0.0;

    for (size_t i = 0; i < estimated.size(); ++i) {
        double dx = estimated[i].position[0] - groundTruth[i].position[0];
        double dy = estimated[i].position[1] - groundTruth[i].position[1];
        double dz = estimated[i].position[2] - groundTruth[i].position[2];

        sumSquaredError += dx * dx + dy * dy + dz * dz;
    }

    return std::sqrt(sumSquaredError / estimated.size());
}

// Load ground truth trajectory from file
bool loadGroundTruth(const std::string& filePath, std::vector<vi_slam::Pose6DoF>& poses) {
    std::ifstream file(filePath);
    if (!file.is_open()) {
        std::cerr << "ERROR: Cannot open ground truth file: " << filePath << std::endl;
        return false;
    }

    poses.clear();
    std::string line;

    while (std::getline(file, line)) {
        // Skip comment lines
        if (line.empty() || line[0] == '#') {
            continue;
        }

        const bool euroc = line.find(',') != std::string::npos;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream iss(line);
        int64_t timestamp;
        double tx, ty, tz, qx, qy, qz, qw;

        if (!(iss >> timestamp >> tx >> ty >> tz)) return false;
        if (euroc) {
            if (!(iss >> qw >> qx >> qy >> qz)) return false;
        } else if (!(iss >> qx >> qy >> qz >> qw)) {
            return false;
        }

        vi_slam::Pose6DoF pose;
        pose.timestampNs = timestamp;
        pose.position = Eigen::Vector3d(tx, ty, tz);
        pose.orientation = Eigen::Quaterniond(qw, qx, qy, qz);
        pose.valid = true;

        poses.push_back(pose);
    }

    return !poses.empty();
}

// Exercise the real file reader, E2E replay and ATE arithmetic without requiring
// a downloaded dataset or claiming any accuracy for the placeholder adapter.
int selfTest() {
    SessionFiles files;
    files.writeEuroc();
    E2ETestFixture fixture;
    if (!fixture.setUp() || !fixture.loadRecordedSequence(files.root.string()) ||
        fixture.getNumTestSamples() != 3) return 1;
    const auto sample = fixture.getTestSample(1);
    if (sample.timestampNs != SessionFiles::startNs + 50000000 ||
        sample.image.at<unsigned char>(0, 0) != 10 || sample.imuMeasurements.size() != 10 ||
        sample.imuMeasurements.front().angularVelocity.x() != 1 ||
        sample.imuMeasurements.back().acceleration.z() != 6) return 1;
    const auto replay = fixture.runStreamingTest(3);
    if (!replay.success || replay.processedFrames != 3 || replay.droppedFrames) return 1;

    const auto path = files.root / "mav0/state_groundtruth_estimate0/data.csv";
    std::vector<Pose6DoF> reference;
    if (!loadGroundTruth(path.string(), reference) || reference.size() != 3 ||
        reference[1].position.x() != 10 || reference[0].orientation.w() != 1) return 1;
    auto offset = reference;
    for (auto& pose : offset) pose.position.y() += 0.05;
    if (std::abs(computeATERMSE(offset, reference) - 0.05) > 1e-9 ||
        computeATERMSE(std::vector<Pose6DoF>(), reference) >= 0) return 1;

    std::cout << "PASS: EuRoC file replay and ATE arithmetic self-test" << std::endl;
    return 0;
}

int main(int argc, char** argv) {
    std::cout << "=== EuRoC Dataset Benchmark Test ===" << std::endl;

    if (argc == 2 && std::string(argv[1]) == "--self-test") return selfTest();
    const bool replayOnly = argc == 3 && std::string(argv[2]) == "--replay-only";
    const std::string datasetPath = argc > 1 ? argv[1] : "/tmp/euroc_mh_01";
    auto root = std::filesystem::path(datasetPath);
    if (std::filesystem::is_directory(root / "mav0")) root /= "mav0";
    const std::string groundTruthPath = argc > 2 && !replayOnly
        ? argv[2] : (root / "state_groundtruth_estimate0/data.csv").string();

    // Create test fixture
    E2ETestFixture fixture;

    // Setup
    std::cout << "\n[1/6] Setting up test environment..." << std::endl;
    if (!fixture.setUp()) {
        std::cerr << "FAIL: Test setup failed" << std::endl;
        return 1;
    }
    std::cout << "PASS: Test environment setup complete" << std::endl;

    // Load EuRoC sequence
    std::cout << "\n[2/6] Loading EuRoC MH_01 sequence..." << std::endl;
    if (!fixture.loadRecordedSequence(datasetPath)) {
        std::cerr << "FAIL: Failed to load EuRoC sequence" << std::endl;
        std::cerr << "Hint: Provide dataset path as first argument" << std::endl;
        fixture.tearDown();
        return 1;
    }
    std::cout << "PASS: Loaded " << fixture.getNumTestSamples() << " samples" << std::endl;

    // Load ground truth
    std::cout << "\n[3/6] Loading ground truth trajectory..." << std::endl;
    std::vector<Pose6DoF> groundTruth;
    if (!loadGroundTruth(groundTruthPath, groundTruth)) {
        std::cerr << "FAIL: Failed to load ground truth" << std::endl;
        std::cerr << "Hint: Provide ground truth path as second argument" << std::endl;
        fixture.tearDown();
        return 1;
    }
    std::cout << "PASS: Loaded " << groundTruth.size() << " ground truth poses" << std::endl;

    // Run SLAM processing
    std::cout << "\n[4/6] Running SLAM processing..." << std::endl;
    const size_t numFrames = fixture.getNumTestSamples();
    E2ETestResult result = fixture.runStreamingTest(numFrames);

    if (!result.success) {
        std::cerr << "FAIL: SLAM processing failed - " << result.errorMessage << std::endl;
        fixture.tearDown();
        return 1;
    }

    std::cout << "PASS: SLAM processing completed" << std::endl;
    std::cout << "  Processed frames: " << result.processedFrames << std::endl;
    std::cout << "  Average latency: " << result.averageLatencyMs << " ms" << std::endl;

    if (replayOnly) {
        std::cout << "Replay only. No trajectory accuracy measurement requested." << std::endl;
        return result.processedFrames == numFrames && !result.droppedFrames ? 0 : 1;
    }

    // Align trajectories and compute ATE
    std::cout << "\n[5/6] Computing trajectory accuracy (ATE RMSE)..." << std::endl;

    const auto& estimatedPoses = fixture.getReceivedPoses();
    if (estimatedPoses.empty()) {
        std::cerr << "No estimated poses. ATE is unavailable." << std::endl;
        return 1;
    }

    // Compute ATE RMSE
    double ateRMSE = computeATERMSE(estimatedPoses, groundTruth);

    if (ateRMSE < 0) {
        std::cerr << "FAIL: Could not compute ATE (trajectory size mismatch)" << std::endl;
        fixture.tearDown();
        return 1;
    }

    std::cout << "Computed ATE RMSE: " << ateRMSE << " m" << std::endl;

    // Verify accuracy requirement
    std::cout << "\n[6/6] Verifying accuracy requirement..." << std::endl;
    const double targetATE = 0.1;  // Target: < 0.1m

    if (ateRMSE > targetATE) {
        std::cerr << "FAIL: ATE RMSE (" << ateRMSE
                  << " m) exceeds target (" << targetATE << " m)" << std::endl;
        fixture.tearDown();
        return 1;
    }

    std::cout << "PASS: Accuracy requirement met" << std::endl;

    // Cleanup
    fixture.tearDown();

    // Summary
    std::cout << "\n=== Benchmark Summary ===" << std::endl;
    std::cout << "All EuRoC benchmark tests passed!" << std::endl;
    std::cout << "\nAccuracy Metrics:" << std::endl;
    std::cout << "  Dataset: EuRoC MH_01" << std::endl;
    std::cout << "  Total frames: " << result.processedFrames << std::endl;
    std::cout << "  ATE RMSE: " << ateRMSE << " m (target: < " << targetATE << " m)" << std::endl;
    std::cout << "\nPerformance Metrics:" << std::endl;
    std::cout << "  Average latency: " << result.averageLatencyMs << " ms" << std::endl;
    std::cout << "  Max latency: " << result.maxLatencyMs << " ms" << std::endl;

    return 0;
}
