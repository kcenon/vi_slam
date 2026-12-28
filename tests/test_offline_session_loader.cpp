#include "offline/quality_report.hpp"
#include "offline_fixture.hpp"
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>

using vi_slam::testing::SessionFiles;
using namespace vi_slam::offline;

namespace {

void check(bool valid, const std::string& reason) {
    if (!valid) throw std::runtime_error(reason);
}

void expectInvalid(const SessionFiles& files, const std::string& reason) {
    try {
        OfflineSessionLoader session(files.root);
    } catch (const std::exception&) {
        return;
    }
    throw std::runtime_error("Accepted invalid input: " + reason);
}

void writeAndroid(const SessionFiles& files) {
    const auto& root = files.root;
    std::ofstream(root / "calibration.yaml")
        << "cam0:\n  resolution: [320, 240]\n  intrinsics: [200, 200, 160, 120]\n"
        << "  distortion_coeffs: [0, 0, 0, 0]\n  reprojection_error: 0.32\nH_cam: 1.25\n"
        << "T_cam_imu:\n  - [1,0,0,0]\n  - [0,1,0,0]\n  - [0,0,1,0]\n  - [0,0,0,1]\n";
    std::ofstream(root / "metadata.json") << R"({
        "frame_count": 3, "imu_sample_count": 44, "dropped_frames": 1, "encoder_drops": 1,
        "camera": {"fps": 30, "width": 320, "height": 240,
        "SENSOR_INFO_TIMESTAMP_SOURCE": "REALTIME", "INFO_SUPPORTED_HARDWARE_LEVEL": "LIMITED"}
    })";
    std::ofstream(root / "frames.csv")
        << "frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns\n"
        << "0,100000000,100500000,1000001,9000000\n"
        << "1,133333333,134333333,2000000,11000000\n"
        << "2,200000000,,,\n";
    std::ofstream imu(root / "imu_data.csv");
    imu << "timestamp_ns,sensor_type,x,y,z\n";
    for (int i = 0; i < 22; ++i) {
        const auto ns = 100000000 + i * 5000000;
        imu << ns << ",accel," << i << ",0,9.81\n" << ns << ",gyro,1,2,3\n";
    }

    cv::VideoWriter video((root / "video.mp4").string(), cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
                          30, cv::Size(320, 240));
    check(video.isOpened(), "Cannot create MP4 test file");
    cv::Mat image(240, 320, CV_8UC3, cv::Scalar::all(0));
    video.write(image);
    cv::line(image, {10, 10}, {300, 10}, cv::Scalar::all(255), 4);
    video.write(image);
    for (int y = 0; y < 240; y += 16) {
        for (int x = y % 32; x < 320; x += 32) {
            cv::rectangle(image, {x, y, 16, 16}, cv::Scalar::all(255), cv::FILLED);
        }
    }
    video.write(image);
}

void androidReport() {
    SessionFiles files;
    writeAndroid(files);
    OfflineSessionLoader session(files.root);
    check(!session.info().euroc && session.info().cameraHeightM == 1.25, "Android calibration");
    check(session.frames()[0].timestampNs() == 100500000, "Odd exposure midpoint");
    check(!session.frames()[2].midNs && !session.frames()[2].rollingSkewNs, "Unavailable optics");
    size_t callbacks = 0, imuSamples = 0;
    auto report = analyzeSession(session, [&](size_t index, const cv::Mat& image) {
        check(index == callbacks++ && image.cols == 320, "Playback order and image size");
        const auto imu = session.imuForFrame(index);
        for (const auto& sample : imu) {
            check(sample.timestampNs <= session.frames()[index].timestampNs(), "Future sample");
            if (index) check(sample.timestampNs > session.frames()[index - 1].timestampNs(), "Repeated IMU");
        }
        imuSamples += imu.size();
    });
    check(callbacks == 3 && imuSamples == 21, "Replay boundaries");
    check(report.countsMatch && report.clocksAligned, "Count and time coverage");
    check(report.gapDrops == 1 && report.dropPercent == 25, "Do not double-count encoder gaps");
    check(report.intervalsMs.count == 2 && std::abs(report.intervalsMs.p50 - 50) < 1e-6, "Intervals");
    check(report.jitterMs.p95 > 30 && report.nominalShortfallPercent == 25, "Jitter and shortfall");
    check(report.missingOptics == 1 && report.exposureNs.count == 2 &&
          report.exposureNs.p50 == 1500000.5 && report.rollingSkewNs.p50 == 10000000, "Optics");
    check(report.accel.hz == 200 && report.gyro.hz == 200 && !report.info.imuReversals &&
          !report.gyro.duplicates && !report.accel.duplicates, "Simultaneous sensor timestamps");
    check(report.corners.minimum == 0 && report.corners.maximum >= 100 &&
          report.edges.maximum > 0 && report.lowFeatureFrames == 2, "Image feature distributions");
    check(report.verdict() == "NO_GO" && report.summary().find("NO_GO") != std::string::npos, "Report");
    const auto path = files.root / "quality_report.json";
    report.writeJson(path);
    cv::FileStorage json(path.string(), cv::FileStorage::READ);
    check(json["decoded_frames"].real() == 3 && json["gyro"]["hz"].real() == 200 &&
          json["rolling_skew_ns"]["p50"].real() == 10000000, "JSON metrics");

    session.rewind();
    cv::Mat first;
    check(session.readImage(first) && cv::mean(first)[0] < 5, "Rewind to first frame");
}

void invalidInput() {
    SessionFiles files;
    expectInvalid(files, "missing recording");
    writeAndroid(files);
    const auto imu = files.root / "imu_data.csv";
    std::ofstream(files.root / "frames.csv")
        << "frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns\n"
        << "0,100000000,101000000,2000000,9000000\n"
        << "1,133333333,134333333,2000000,9000000\n"
        << "2,200000000,201000000,2000000,9000000\n";
    {
        OfflineSessionLoader earlyStop(files.root);
        const auto cutoff = analyzeSession(earlyStop);
        check(!cutoff.clocksAligned && cutoff.accel.leadMs == 0 &&
              cutoff.accel.tailMs == -6 && cutoff.gyro.tailMs == -6, "IMU ends during sensor readout");
    }
    {
        std::ofstream out(imu, std::ios::app);
        out << "205000000,gyro,1,2,3\n195000000,accel,1,2,3\n";
    }
    OfflineSessionLoader bad(files.root);
    const auto report = analyzeSession(bad);
    check(report.gyro.duplicates == 1 && report.accel.duplicates == 1 &&
          report.accel.reversals == 1 && report.info.imuReversals == 1, "Raw order violations");
    check(!report.countsMatch && bad.imuForFrame(1).empty(), "Invalid input isolated from replay");

    std::ofstream(imu) << "timestamp_ns,sensor_type,x,y,z\n"
                       << "100000000,accel,0,0,0\n102500000,gyro,1,2,3\n105000000,accel,2,4,6\n";
    OfflineSessionLoader shortImu(files.root);
    const auto paired = shortImu.imuForFrame(1);
    check(paired.size() == 1 && paired.front().acceleration.z() == 3, "Asynchronous sensor pairing");
    check(!analyzeSession(shortImu).clocksAligned, "Truncated IMU coverage");
    std::ofstream(imu, std::ios::app) << "110000000,gyro,nan,0,0\n";
    expectInvalid(files, "non-finite sensor reading");
    std::ofstream(imu) << "timestamp_ns,sensor_type,x,y,z\n";
    std::ofstream(files.root / "frames.csv", std::ios::app) << "3,233333333,233333333,1000000,1\n";
    expectInvalid(files, "incorrect midpoint");
}

void mismatchedTimelines() {
    SessionFiles files;
    writeAndroid(files);
    // A consistently slow sensor has no whole missing intervals.
    std::ofstream(files.root / "frames.csv")
        << "frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns\n"
        << "0,100000000,101000000,2000000,0\n"
        << "1,142000000,143000000,2000000,0\n"
        << "2,184000000,185000000,2000000,0\n";
    std::ofstream(files.root / "metadata.json") << R"({
        "frame_count": 3, "imu_sample_count": 44, "dropped_frames": 0,
        "camera": {"fps": 30, "SENSOR_INFO_TIMESTAMP_SOURCE": "UNKNOWN",
                   "INFO_SUPPORTED_HARDWARE_LEVEL": "LIMITED"}
    })";
    {
        OfflineSessionLoader session(files.root);
        const auto report = analyzeSession(session);
        check(report.countsMatch && report.dropPercent == 0 && report.nominalShortfallPercent == 25,
              "Uniform slow cadence must not be treated as dropped captures");
        check(!report.clocksAligned && report.gyro.coversCamera(), "Unverified clock domain");
        check(!report.missingOptics && report.rollingSkewNs.count == 3, "Zero skew is known");
    }
    std::ofstream(files.root / "frames.csv", std::ios::app) << "3,226000000,235000000,18000000,0\n";
    OfflineSessionLoader session(files.root);
    const auto report = analyzeSession(session);
    check(!report.countsMatch && report.frames == 4 && report.decoded == 3 &&
          report.dropPercent == 25 && report.overExposureLimit == 1, "Truncated video and long exposure");
}

void eurocReport() {
    SessionFiles files;
    files.writeEuroc();
    OfflineSessionLoader session(files.root);
    check(session.info().euroc && session.frames().front().timestampNs() == SessionFiles::startNs,
          "Exact EuRoC nanosecond timestamp");
    check(session.gyro()[0].value.z() == 3 && session.accel()[0].value.x() == 4, "EuRoC axis order");
    const auto report = analyzeSession(session);
    check(report.decoded == 3 && report.dropPercent == 0 && report.clocksAligned &&
          report.corners.maximum == 0 && !report.exposureNs.count &&
          report.verdict() == "REFERENCE_ONLY", "EuRoC reference quality");
    const auto mav = files.root / "mav0";
    OfflineSessionLoader direct(mav);
    check(direct.imuForFrame(1).size() == 10, "Direct mav0 path");
    std::ofstream(mav / "cam0/data.csv") << "100000000,../../missing.png\n";
    expectInvalid(files, "invalid image filename");
}

void thresholds() {
    QualityReport report;
    report.durationSec = 600;
    report.accel.hz = report.gyro.hz = 200;
    report.info.reprojectionErrorPx = 0.499;
    report.dropPercent = 0.99;
    report.clocksAligned = report.countsMatch = true;
    check(report.verdict() == "FIELD_REVIEW_REQUIRED", "Never certify a drive from metrics alone");
    report.dropPercent = 1;
    report.info.reprojectionErrorPx = 0.5;
    report.accel.hz = 199.99;
    report.lowFeatureFrames = 1;
    check(report.failures().size() == 4 && report.verdict() == "NO_GO", "Strict P1 boundaries");
}

}  // namespace

int main() try {
    androidReport();
    invalidInput();
    mismatchedTimelines();
    eurocReport();
    thresholds();
    std::cout << "PASS: Offline Android and EuRoC sessions, diagnostics and gates\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
}
