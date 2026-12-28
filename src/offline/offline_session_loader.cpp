#include "offline/offline_session_loader.hpp"
#include "offline/yaml.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <opencv2/imgcodecs.hpp>

namespace vi_slam::offline {
namespace fs = std::filesystem;

namespace {

using Row = std::vector<std::string>;

template<class ReadRow>
void readCsv(const fs::path& path, const std::string& header, size_t columns, ReadRow read) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Cannot open " + path.string());
    }

    std::string line;
    size_t number = 0;
    while (std::getline(in, line)) {
        ++number;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (number == 1 && !header.empty()) {
            if (line != header) {
                throw std::runtime_error("Unexpected CSV header in " + path.string());
            }
            continue;
        }
        if (line.empty() || line.front() == '#') {
            continue;
        }
        Row fields;
        size_t start = 0;
        do {
            const auto end = line.find(',', start);
            fields.push_back(line.substr(start, end - start));
            start = end == std::string::npos ? end : end + 1;
        } while (start != std::string::npos);
        try {
            if (fields.size() != columns) {
                throw std::runtime_error("Unexpected column count");
            }
            read(fields);
        } catch (const std::exception& e) {
            throw std::runtime_error(path.string() + ":" + std::to_string(number) + " " + e.what());
        }
    }
    if (in.bad() || !number) {
        throw std::runtime_error("Cannot read " + path.string());
    }
}

int64_t integer(const std::string& text) {
    int64_t result = 0;
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, result);
    if (parsed.ec != std::errc{} || parsed.ptr != end || result < 0) {
        throw std::runtime_error("Invalid index or nanosecond timestamp");
    }
    return result;
}

std::optional<int64_t> optionalNs(const std::string& text) {
    if (text.empty()) {
        return std::nullopt;
    }
    return integer(text);
}

Eigen::Vector3d axes(const Row& row, size_t first) {
    Eigen::Vector3d result;
    for (int i = 0; i < 3; ++i) {
        size_t used = 0;
        result[i] = std::stod(row[first + i], &used);
        if (!std::isfinite(result[i]) || used != row[first + i].size()) {
            throw std::runtime_error("Invalid IMU value");
        }
    }
    return result;
}

int count(const cv::FileNode& node) {
    if (!node.isInt() || node.real() < 0) {
        throw std::runtime_error("Invalid or missing session count");
    }
    return static_cast<int>(node);
}

bool numericVector(const cv::FileNode& values, size_t size) {
    if (!values.isSeq() || values.size() != size) return false;
    for (const auto& value : values) {
        if ((!value.isReal() && !value.isInt()) || !std::isfinite(value.real())) return false;
    }
    return true;
}

void loadCamera(const cv::FileNode& camera, SessionInfo& info) {
    const auto intrinsics = camera["intrinsics"];
    const auto resolution = camera["resolution"];
    if (!numericVector(intrinsics, 4) || !numericVector(resolution, 2) ||
        !(intrinsics[0].real() > 0) || !(intrinsics[1].real() > 0)) {
        throw std::runtime_error("Invalid camera intrinsics or resolution");
    }
    info.resolution = {count(resolution[0]), count(resolution[1])};
    if (info.resolution.width == 0 || info.resolution.height == 0) {
        throw std::runtime_error("Empty camera resolution");
    }
    if (!camera["reprojection_error"].empty()) {
        const auto rms = camera["reprojection_error"];
        if ((!rms.isReal() && !rms.isInt()) || !std::isfinite(rms.real()) || rms.real() < 0) {
            throw std::runtime_error("Invalid calibration reprojection error");
        }
        info.reprojectionErrorPx = rms.real();
    }
}

}  // namespace

OfflineSessionLoader::OfflineSessionLoader(const fs::path& directory) {
    const auto mav = fs::is_directory(directory / "mav0") ? directory / "mav0" : directory;
    if (fs::exists(mav / "cam0/data.csv")) {
        loadEuroc(mav);
    } else {
        loadAndroid(directory);
    }
    if (frames_.empty() || !std::isfinite(info_.fps) || info_.fps <= 0 || info_.fps > 1000) {
        throw std::runtime_error("Session needs a frame timeline and a valid camera rate");
    }
    for (size_t i = 1; i < frames_.size(); ++i) {
        if (frames_[i].startNs <= frames_[i - 1].startNs ||
            frames_[i].timestampNs() <= frames_[i - 1].timestampNs()) {
            throw std::runtime_error("Non-increasing camera timestamp at frame " + std::to_string(i));
        }
    }
    pairImu();
    rewind();
}

void OfflineSessionLoader::loadAndroid(const fs::path& root) {
    video_ = root / "video.mp4";
    calibration_ = root / "calibration.yaml";
    const auto yaml = readYaml(calibration_);
    loadCamera(yaml["cam0"], info_);
    const auto distortion = yaml["cam0"]["distortion_coeffs"];
    const auto transform = yaml["T_cam_imu"];
    if (distortion.size() < 4 || !numericVector(distortion, distortion.size()) ||
        !transform.isSeq() || transform.size() != 4) {
        throw std::runtime_error("Missing distortion coefficients or T_cam_imu in calibration.yaml");
    }
    for (const auto& row : transform) {
        if (!numericVector(row, 4)) throw std::runtime_error("Invalid T_cam_imu in calibration.yaml");
    }
    const auto height = yaml["H_cam"];
    if ((!height.isReal() && !height.isInt()) || !std::isfinite(height.real()) || height.real() <= 0) {
        throw std::runtime_error("Missing or invalid H_cam in calibration.yaml");
    }
    info_.cameraHeightM = height.real();

    const cv::FileStorage json((root / "metadata.json").string(), cv::FileStorage::READ);
    if (!json.isOpened() || !json["camera"].isMap()) {
        throw std::runtime_error("Missing or invalid metadata.json");
    }
    const auto camera = json["camera"];
    if ((!camera["width"].empty() && count(camera["width"]) != info_.resolution.width) ||
        (!camera["height"].empty() && count(camera["height"]) != info_.resolution.height)) {
        throw std::runtime_error("Different camera resolutions in metadata.json and calibration.yaml");
    }
    info_.fps = camera["fps"].real();
    info_.timestampSource = camera["SENSOR_INFO_TIMESTAMP_SOURCE"].string();
    info_.hardwareLevel = camera["INFO_SUPPORTED_HARDWARE_LEVEL"].string();
    info_.frameCount = count(json["frame_count"]);
    info_.droppedFrames = count(json["dropped_frames"]);
    info_.imuSampleCount = count(json["imu_sample_count"]);
    if (!json["encoder_drops"].empty()) {
        info_.encoderDrops = count(json["encoder_drops"]);
    }
    if (!json["imu_rejected"].empty()) {
        info_.imuRejected = count(json["imu_rejected"]);
    }

    readCsv(root / "frames.csv", "frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns",
            5, [&](const Row& row) {
        FrameTiming frame{integer(row[1]), optionalNs(row[2]), optionalNs(row[3]), optionalNs(row[4])};
        if (integer(row[0]) != static_cast<int64_t>(frames_.size())) {
            throw std::runtime_error("Frame index must match the video ordinal");
        }
        if (frame.midNs.has_value() != frame.exposureNs.has_value() ||
            (frame.midNs && (*frame.exposureNs == 0 ||
                             *frame.midNs - frame.startNs != *frame.exposureNs / 2))) {
            throw std::runtime_error("Invalid exposure midpoint");
        }
        frames_.push_back(frame);
    });

    int64_t previous = -1;
    readCsv(root / "imu_data.csv", "timestamp_ns,sensor_type,x,y,z", 5, [&](const Row& row) {
        const auto time = integer(row[0]);
        info_.imuReversals += time < previous;
        previous = time;
        if (row[1] != "accel" && row[1] != "gyro") {
            throw std::runtime_error("Unknown IMU sensor");
        }
        (row[1] == "accel" ? accel_ : gyro_).push_back({time, axes(row, 2)});
    });
}

void OfflineSessionLoader::loadEuroc(const fs::path& root) {
    info_.euroc = true;
    calibration_ = root / "cam0/sensor.yaml";
    const auto yaml = readYaml(calibration_);
    loadCamera(yaml.root(), info_);
    info_.fps = yaml["rate_hz"].real();
    info_.timestampSource = "EuRoC";
    info_.hardwareLevel = "n/a";
    readCsv(root / "cam0/data.csv", "", 2, [&](const Row& row) {
        const fs::path name(row[1]);
        if (name.empty() || name.has_parent_path() || name == "." || name == "..") {
            throw std::runtime_error("Expected an image filename");
        }
        frames_.push_back({integer(row[0]), std::nullopt, std::nullopt, std::nullopt});
        images_.push_back(root / "cam0/data" / name);
    });
    readCsv(root / "imu0/data.csv", "", 7, [&](const Row& row) {
        const auto time = integer(row[0]);
        if (!gyro_.empty() && time < gyro_.back().timestampNs) {
            ++info_.imuReversals;
        }
        gyro_.push_back({time, axes(row, 1)});
        accel_.push_back({time, axes(row, 4)});
    });
    info_.frameCount = static_cast<int>(frames_.size());
    info_.imuSampleCount = static_cast<int>(accel_.size() + gyro_.size());
}

void OfflineSessionLoader::rewind() {
    nextImage_ = 0;
    if (!video_.empty() && (!fs::is_regular_file(video_) || !capture_.open(video_.string()))) {
        throw std::runtime_error("Cannot decode " + video_.string());
    }
}

bool OfflineSessionLoader::readImage(cv::Mat& image) {
    if (info_.euroc) {
        if (nextImage_ >= images_.size()) {
            return false;
        }
        image = cv::imread(images_[nextImage_].string(), cv::IMREAD_GRAYSCALE);
        if (image.empty()) {
            throw std::runtime_error("Cannot decode " + images_[nextImage_].string());
        }
    } else if (!capture_.read(image)) {
        return false;
    }
    if (image.size() != info_.resolution) {
        throw std::runtime_error("Frame dimensions do not match calibration");
    }
    ++nextImage_;
    return true;
}

void OfflineSessionLoader::pairImu() {
    // Leave corrupt input available for diagnostics, but never feed it to the engine.
    auto invalid = [](const auto& stream) {
        return std::adjacent_find(stream.begin(), stream.end(), [](const auto& a, const auto& b) {
            return a.timestampNs >= b.timestampNs;
        }) != stream.end();
    };
    if (info_.imuReversals || invalid(accel_) || invalid(gyro_) || accel_.empty()) {
        return;
    }
    paired_.reserve(gyro_.size());
    size_t upper = 0;
    for (const auto& gyro : gyro_) {
        while (upper < accel_.size() && accel_[upper].timestampNs < gyro.timestampNs) {
            ++upper;
        }
        if (upper == accel_.size()) {
            break;
        }
        IMUSample sample;
        sample.timestampNs = gyro.timestampNs;
        sample.angularVelocity = gyro.value;
        const auto& after = accel_[upper];
        if (gyro.timestampNs == after.timestampNs) {
            sample.acceleration = after.value;
        } else if (upper > 0) {
            const auto& before = accel_[upper - 1];
            const double ratio = static_cast<double>(gyro.timestampNs - before.timestampNs) /
                                 (after.timestampNs - before.timestampNs);
            sample.acceleration = before.value + ratio * (after.value - before.value);
        } else {
            continue;
        }
        paired_.push_back(sample);
    }
}

std::vector<IMUSample> OfflineSessionLoader::imuForFrame(size_t index) const {
    const auto endAt = [&](size_t frame) {
        return std::upper_bound(paired_.begin(), paired_.end(), frames_.at(frame).timestampNs(),
                                [](int64_t ns, const IMUSample& sample) { return ns < sample.timestampNs; });
    };
    return {index == 0 ? paired_.begin() : endAt(index - 1), endAt(index)};
}

}  // namespace vi_slam::offline
