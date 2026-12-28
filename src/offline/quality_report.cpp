#include "offline/quality_report.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <unordered_set>

namespace vi_slam::offline {
namespace {

Distribution summarize(std::vector<double>& values) {
    if (values.empty()) {
        return {};
    }
    std::sort(values.begin(), values.end());
    const auto percentile = [&](double p) {
        const auto position = (values.size() - 1) * p;
        const auto lower = static_cast<size_t>(position);
        const auto upper = static_cast<size_t>(std::ceil(position));
        return values[lower] + (values[upper] - values[lower]) * (position - lower);
    };
    return {values.size(), values.front(), percentile(.05), percentile(.50), percentile(.95), values.back()};
}

SensorQuality inspectSensor(const std::vector<SensorReading>& samples, int64_t start, int64_t end) {
    SensorQuality quality;
    if (samples.empty()) {
        return quality;
    }
    std::unordered_set<int64_t> seen;
    seen.reserve(samples.size());
    int64_t previous = -1;
    int64_t first = samples.front().timestampNs, last = first;
    for (const auto& sample : samples) {
        const auto t = sample.timestampNs;
        quality.reversals += t < previous;
        quality.duplicates += !seen.insert(t).second;
        first = std::min(first, t);
        last = std::max(last, t);
        previous = t;
    }
    quality.samples = samples.size();
    if (last > first) {
        quality.hz = (seen.size() - 1) * 1e9 / (last - first);
    }
    quality.leadMs = (start - first) / 1e6;
    quality.tailMs = (last - end) / 1e6;
    return quality;
}

void inspectTimeline(QualityReport& report, const OfflineSessionLoader& loader) {
    const auto& frames = loader.frames();
    const auto& info = report.info;
    report.frames = frames.size();
    report.durationSec = (frames.back().startNs - frames.front().startNs) / 1e9;
    if (report.durationSec > 0) {
        report.effectiveFps = (frames.size() - 1) / report.durationSec;
    }

    // Match Android's IMU stop condition. Midpoints drive playback, but
    // the IMU must cover the first row through the final row's exposure.
    const auto first = frames.front().startNs;
    auto last = first;
    std::vector<double> intervals, jitter, exposure, skew;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        auto readoutEnd = frame.startNs;
        for (const auto duration : {frame.exposureNs, frame.rollingSkewNs}) {
            if (duration && *duration > std::numeric_limits<int64_t>::max() - readoutEnd) {
                throw std::runtime_error("Camera readout exceeds the timestamp range");
            }
            readoutEnd += duration.value_or(0);
        }
        last = std::max(last, readoutEnd);
        if (i > 0) {
            const double ms = (frame.startNs - frames[i - 1].startNs) / 1e6;
            intervals.push_back(ms);
            jitter.push_back(std::abs(ms - 1000.0 / info.fps));
            const auto periods = std::llround(ms * info.fps / 1000.0);
            if (periods > 1) {
                report.gapDrops += static_cast<size_t>(periods - 1);
            }
        }
        if (frame.exposureNs) {
            exposure.push_back(*frame.exposureNs);
            report.overExposureLimit += *frame.exposureNs > 16600000;
        }
        if (frame.rollingSkewNs) {
            skew.push_back(*frame.rollingSkewNs);
        }
        report.missingOptics += !frame.exposureNs || !frame.rollingSkewNs;
    }
    report.intervalsMs = summarize(intervals);
    report.jitterMs = summarize(jitter);
    report.exposureNs = summarize(exposure);
    report.rollingSkewNs = summarize(skew);

    report.accel = inspectSensor(loader.accel(), first, last);
    report.gyro = inspectSensor(loader.gyro(), first, last);
    report.clocksAligned = (info.euroc || info.timestampSource == "REALTIME") &&
                           report.accel.coversCamera() && report.gyro.coversCamera();
}

}  // namespace

QualityReport analyzeSession(OfflineSessionLoader& loader, const FrameCallback& onFrame) {
    QualityReport report;
    report.info = loader.info();
    inspectTimeline(report, loader);

    std::vector<double> corners, edges;
    corners.reserve(report.frames);
    edges.reserve(report.frames);
    cv::Mat image, gray;
    std::vector<cv::Point2f> points;
    std::vector<cv::Vec4f> lines;
    const auto detector = cv::createLineSegmentDetector(cv::LSD_REFINE_STD, 0.5);
    while (loader.readImage(image)) {
        if (image.channels() == 1) {
            gray = image;
        } else {
            cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
        }
        // Count distinct Shi-Tomasi corners and extended edges separately.
        // A corner at a line endpoint must not be counted twice towards the gate.
        cv::goodFeaturesToTrack(gray, points, 1000, 0.01, 10);
        detector->detect(gray, lines);
        const auto longEdges = std::count_if(lines.begin(), lines.end(), [](const auto& line) {
            return std::hypot(line[0] - line[2], line[1] - line[3]) >= 24;
        });
        corners.push_back(points.size());
        edges.push_back(longEdges);
        report.lowFeatureFrames += points.size() < 100;
        if (onFrame && report.decoded < report.frames) {
            onFrame(report.decoded, image);
        }
        ++report.decoded;
    }
    if (!report.decoded) {
        throw std::runtime_error("No decodable frames in session");
    }
    report.corners = summarize(corners);
    report.edges = summarize(edges);

    const auto& info = report.info;
    const auto expected = std::max(report.frames, static_cast<size_t>(info.frameCount));
    report.countsMatch = report.decoded == report.frames && report.frames == static_cast<size_t>(info.frameCount) &&
                         report.accel.samples + report.gyro.samples == static_cast<size_t>(info.imuSampleCount);
    // Android dropped_frames already includes encoder drops. A timestamp gap
    // can reflect the same loss. Never add the two estimates together.
    const auto missing = std::max({report.gapDrops, static_cast<size_t>(info.droppedFrames),
                                   static_cast<size_t>(info.encoderDrops)});
    const double total = expected + missing;
    const auto matched = std::min(report.frames, report.decoded);
    report.dropPercent = 100.0 * (total - matched) / total;
    const double nominal = std::round(report.durationSec * info.fps) + 1;
    report.nominalShortfallPercent = 100.0 * std::max(0.0, nominal - matched) / nominal;
    return report;
}

std::vector<std::string> QualityReport::failures() const {
    std::vector<std::string> reasons;
    if (durationSec < 600) reasons.emplace_back("Camera span below 600 s");
    if (dropPercent >= 1) reasons.emplace_back("Dropped frames >= 1%");
    if (accel.hz < 200 || gyro.hz < 200) reasons.emplace_back("IMU below 200 Hz per sensor");
    if (info.imuReversals || info.imuRejected || accel.duplicates || gyro.duplicates ||
        accel.reversals || gyro.reversals) {
        reasons.emplace_back("Duplicate, out-of-order or rejected IMU events");
    }
    if (!info.reprojectionErrorPx || *info.reprojectionErrorPx >= 0.5) {
        reasons.emplace_back("Reprojection error missing or >= 0.5 px");
    }
    if (lowFeatureFrames) reasons.emplace_back("Frames with fewer than 100 corners");
    if (!countsMatch) reasons.emplace_back("Video, metadata or CSV count mismatch");
    if (!clocksAligned) reasons.emplace_back("Clock source or IMU coverage unverified");
    if (missingOptics) reasons.emplace_back("Incomplete optical metadata");
    return reasons;
}

std::string QualityReport::verdict() const {
    if (info.euroc) {
        return "REFERENCE_ONLY";
    }
    return failures().empty() ? "FIELD_REVIEW_REQUIRED" : "NO_GO";
}

std::string QualityReport::summary() const {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    out << "Step P1 data quality  |  " << verdict() << '\n'
        << "Source: " << (info.euroc ? "EuRoC" : "Android") << "  " << info.timestampSource
        << "  " << info.hardwareLevel << "  " << info.resolution.width << "x" << info.resolution.height << '\n'
        << "Decoded / timeline / metadata: " << decoded << " / " << frames << " / " << info.frameCount
        << "  |  counts " << (countsMatch ? "match" : "MISMATCH") << '\n'
        << "Camera: " << durationSec << " s  |  " << effectiveFps << " / " << info.fps << " fps\n"
        << "Drops: " << dropPercent << "%  |  nominal shortfall: " << nominalShortfallPercent << "%\n"
        << "Gap estimate: " << gapDrops << "  |  logger: " << info.droppedFrames
        << "  |  encoder: " << info.encoderDrops << "\n\n";
    const auto sensor = [&](const char* label, const SensorQuality& s) {
        out << label << "  " << s.hz << " Hz  |  " << s.samples << " samples\n"
            << "  duplicates / reversals: " << s.duplicates << " / " << s.reversals
            << "  |  lead / tail (ms): " << s.leadMs << " / " << s.tailMs << '\n';
    };
    sensor("Accel", accel);
    sensor("Gyro ", gyro);
    out << "IMU file reversals / logger rejects: " << info.imuReversals << " / " << info.imuRejected << '\n'
        << "Camera clock and IMU coverage: " << (clocksAligned ? "OK" : "CHECK") << "\n\n"
        << "Metric                  min / p05 / p50 / p95 / max\n";
    const auto show = [&](const char* name, const Distribution& d, int precision) {
        out << std::left << std::setw(23) << name << std::setprecision(precision);
        if (!d.count) {
            out << "unavailable\n";
        } else {
            out << d.minimum << " / " << d.p05 << " / " << d.p50 << " / " << d.p95 << " / " << d.maximum << '\n';
        }
    };
    show("Frame interval (ms)", intervalsMs, 3);
    show("Abs. jitter (ms)", jitterMs, 3);
    show("Exposure (ns)", exposureNs, 0);
    show("Rolling skew (ns)", rollingSkewNs, 0);
    show("Corners / frame", corners, 0);
    show("Edges / frame", edges, 0);
    out << "Missing optics: " << missingOptics << "  |  exposure > 16.6 ms: " << overExposureLimit << '\n'
        << "Frames below 100 corners: " << lowFeatureFrames << '\n' << std::setprecision(4);
    if (info.cameraHeightM) out << "H_cam: " << *info.cameraHeightM << " m  ";
    if (info.reprojectionErrorPx) out << "Reprojection: " << *info.reprojectionErrorPx << " px";
    out << "\n\n";
    if (!info.euroc) {
        for (const auto& reason : failures()) out << "- " << reason << '\n';
        out << "Verify a 10 min underground drive at 5 km/h before P2.\n";
    }
    return out.str();
}

void QualityReport::writeJson(const std::filesystem::path& path) const {
    cv::FileStorage json("", cv::FileStorage::WRITE | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_JSON);
    json << "step" << "P1" << "verdict" << verdict()
         << "format" << (info.euroc ? "EuRoC" : "Android")
         << "timestamp_source" << info.timestampSource << "hardware_level" << info.hardwareLevel
         << "width" << info.resolution.width << "height" << info.resolution.height
         << "metadata_imu_samples" << info.imuSampleCount
         << "decoded_frames" << int(decoded) << "timeline_frames" << int(frames)
         << "metadata_frames" << info.frameCount << "counts_match" << int(countsMatch)
         << "duration_s" << durationSec << "effective_fps" << effectiveFps << "target_fps" << info.fps
         << "drop_percent" << dropPercent << "nominal_shortfall_percent" << nominalShortfallPercent
         << "gap_drops" << double(gapDrops) << "logger_drops" << info.droppedFrames
         << "encoder_drops" << info.encoderDrops << "missing_optics" << int(missingOptics)
         << "exposure_over_16_6_ms" << int(overExposureLimit)
         << "frames_below_100_corners" << int(lowFeatureFrames)
         << "imu_reversals" << int(info.imuReversals) << "imu_rejected" << info.imuRejected
         << "clocks_aligned" << int(clocksAligned);
    if (info.reprojectionErrorPx) json << "reprojection_error_px" << *info.reprojectionErrorPx;
    if (info.cameraHeightM) json << "H_cam" << *info.cameraHeightM;
    const auto sensor = [&](const char* name, const SensorQuality& s) {
        json << name << "{" << "samples" << int(s.samples) << "hz" << s.hz
             << "duplicates" << int(s.duplicates) << "reversals" << int(s.reversals)
             << "lead_ms" << s.leadMs << "tail_ms" << s.tailMs << "covers_camera" << int(s.coversCamera()) << "}";
    };
    sensor("accel", accel);
    sensor("gyro", gyro);
    const auto distribution = [&](const char* name, const Distribution& d) {
        json << name << "{" << "count" << int(d.count);
        if (d.count) {
            json << "min" << d.minimum << "p05" << d.p05 << "p50" << d.p50 << "p95" << d.p95
                 << "max" << d.maximum;
        }
        json << "}";
    };
    distribution("frame_interval_ms", intervalsMs);
    distribution("absolute_jitter_ms", jitterMs);
    distribution("exposure_ns", exposureNs);
    distribution("rolling_skew_ns", rollingSkewNs);
    distribution("corners_per_frame", corners);
    distribution("edge_segments_per_frame", edges);
    json << "failures" << "[";
    if (!info.euroc) {
        for (const auto& reason : failures()) json << reason;
    }
    json << "]";
    std::ofstream output(path);
    output << json.releaseAndGetString();
    output.close();
    if (!output) {
        throw std::runtime_error("Cannot write " + path.string());
    }
}

}  // namespace vi_slam::offline
