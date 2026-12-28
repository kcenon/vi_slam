#include "ui/offline_panel.hpp"
#include "visualizer/gl_core.hpp"
#include "imgui.h"
#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace vi_slam::ui {
namespace {

const ImVec4 accent(.34f, .85f, .80f, 1);
const ImVec4 warning(1, .67f, .34f, 1);

void renderQuality(const offline::QualityReport& r) {
    ImGui::SeparatorText("Camera");
    ImGui::Text("%s   %s   %d x %d", r.info.timestampSource.c_str(), r.info.hardwareLevel.c_str(),
                r.info.resolution.width, r.info.resolution.height);
    ImGui::Text("%.3f s     %.3f fps     target %.0f fps", r.durationSec, r.effectiveFps, r.info.fps);
    ImGui::Text("Video / timeline / metadata     %zu / %zu / %d", r.decoded, r.frames, r.info.frameCount);
    ImGui::Text("Drops %.3f%%     Nominal shortfall %.3f%%", r.dropPercent, r.nominalShortfallPercent);
    ImGui::Text("Gap estimate %zu     Logger %d     Encoder %d",
                r.gapDrops, r.info.droppedFrames, r.info.encoderDrops);
    ImGui::Text("Missing optics %zu     Exposure above 16.6 ms %zu", r.missingOptics, r.overExposureLimit);
    if (r.info.cameraHeightM) ImGui::Text("Camera height %.3f m", *r.info.cameraHeightM);
    if (r.info.reprojectionErrorPx) ImGui::Text("Reprojection RMS %.4f px", *r.info.reprojectionErrorPx);

    ImGui::Spacing();
    ImGui::SeparatorText("Inertial sensors");
    const auto flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit;
    if (ImGui::BeginTable("Sensors", 7, flags)) {
        for (const auto name : {"Stream", "Samples", "Hz", "Duplicates", "Reversals", "Lead ms", "Tail ms"}) {
            ImGui::TableSetupColumn(name);
        }
        ImGui::TableHeadersRow();
        const auto row = [](const char* label, const offline::SensorQuality& s) {
            ImGui::TableNextColumn(); ImGui::TextUnformatted(label);
            ImGui::TableNextColumn(); ImGui::Text("%zu", s.samples);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", s.hz);
            ImGui::TableNextColumn(); ImGui::Text("%zu", s.duplicates);
            ImGui::TableNextColumn(); ImGui::Text("%zu", s.reversals);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", s.leadMs);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", s.tailMs);
        };
        row("Accel", r.accel);
        row("Gyro", r.gyro);
        ImGui::EndTable();
    }
    ImGui::Text("File reversals %zu     Logger rejects %d", r.info.imuReversals, r.info.imuRejected);
    ImGui::TextColored(r.clocksAligned ? accent : warning, "Camera clock and IMU coverage     %s",
                       r.clocksAligned ? "OK" : "CHECK");

    ImGui::Spacing();
    ImGui::SeparatorText("Frame distributions");
    if (ImGui::BeginTable("Distributions", 6, flags)) {
        for (const auto name : {"Metric", "Min", "P05", "Median", "P95", "Max"}) {
            ImGui::TableSetupColumn(name);
        }
        ImGui::TableHeadersRow();
        const auto row = [](const char* label, const offline::Distribution& data, int precision) {
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(label);
            for (const auto value : {data.minimum, data.p05, data.p50, data.p95, data.maximum}) {
                ImGui::TableNextColumn();
                if (data.count) ImGui::Text("%.*f", precision, value);
                else ImGui::TextDisabled("--");
            }
        };
        row("Interval (ms)", r.intervalsMs, 3);
        row("Abs jitter (ms)", r.jitterMs, 3);
        row("Exposure (ns)", r.exposureNs, 0);
        row("Rolling skew (ns)", r.rollingSkewNs, 0);
        row("Corners", r.corners, 0);
        row("Edges", r.edges, 0);
        ImGui::EndTable();
    }
    ImGui::Text("Frames below 100 corners     %zu / %zu", r.lowFeatureFrames, r.decoded);
    ImGui::Spacing();
    ImGui::TextDisabled("Saved to quality_report.json");
}

}  // namespace


OfflinePanel::OfflinePanel(offline::OfflineSessionLoader& session) : session_(session) {
    GLint previous;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous);
    glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    const auto size = session.info().resolution;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, size.width, size.height, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D, previous);
}

OfflinePanel::~OfflinePanel() {
    glDeleteTextures(1, &texture_);
}

void OfflinePanel::upload(const cv::Mat& image) {
    cv::cvtColor(image, rgb_, image.channels() == 1 ? cv::COLOR_GRAY2RGB : cv::COLOR_BGR2RGB);
    GLint previous, alignment;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &alignment);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, rgb_.cols, rgb_.rows, GL_RGB, GL_UNSIGNED_BYTE, rgb_.data);
    glPixelStorei(GL_UNPACK_ALIGNMENT, alignment);
    glBindTexture(GL_TEXTURE_2D, previous);
}

void OfflinePanel::preview(size_t index, const cv::Mat& image) {
    index_ = index;
    upload(image);
    render();
}

void OfflinePanel::startPlayback(const offline::QualityReport& report) {
    playable_ = std::min(report.decoded, session_.frames().size());
    report_ = report;
    restart();
}

void OfflinePanel::restart() {
    session_.rewind();
    index_ = 0;
    playing_ = false;
    cv::Mat first;
    if (!session_.readImage(first)) {
        throw std::runtime_error("Cannot rewind session");
    }
    upload(first);
}

void OfflinePanel::advance() {
    cv::Mat image;
    if (index_ + 1 < playable_ && session_.readImage(image)) {
        ++index_;
        upload(image);
    } else {
        playing_ = false;
    }
}

void OfflinePanel::controls() {
    const auto& frames = session_.frames();
    const double now = ImGui::GetTime();
    if (ImGui::Button(playing_ ? "Pause" : "Play", ImVec2(70, 0))) {
        if (!playing_ && index_ + 1 == playable_) restart();
        playing_ = !playing_;
        if (index_ + 1 < playable_) {
            nextTime_ = now + (frames[index_ + 1].timestampNs() - frames[index_].timestampNs()) / 1e9;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Next frame")) {
        playing_ = false;
        advance();
    }
    ImGui::SameLine();
    if (ImGui::Button("Rewind")) restart();
    if (playing_ && now >= nextTime_) {
        advance();
        if (index_ + 1 < playable_) {
            nextTime_ += (frames[index_ + 1].timestampNs() - frames[index_].timestampNs()) / 1e9;
        } else {
            playing_ = false;
        }
    }
}

void OfflinePanel::render() {
    const auto& frames = session_.frames();
    const auto screen = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(screen);
    ImGui::Begin("Offline session", nullptr, ImGuiWindowFlags_NoDecoration |
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    ImGui::TextColored(accent, "VI-SLAM   /   P1     OFFLINE SESSION");
    ImGui::Separator();
    const bool wide = screen.x >= 1000;
    const float width = wide ? std::min(screen.x * .54f, screen.x - 600) : ImGui::GetContentRegionAvail().x;
    ImGui::BeginChild("Camera", ImVec2(width, wide ? 0 : screen.y * .55f), true);
    if (playable_) {
        controls();
    } else {
        ImGui::TextUnformatted("Analyzing every frame ...");
    }
    const auto& timing = frames[index_];
    const auto duration = (timing.timestampNs() - frames.front().timestampNs()) / 1e9;
    ImGui::Text("Frame %zu of %zu     %.3f s", index_ + 1, playable_ ? playable_ : frames.size(), duration);
    ImGui::ProgressBar(float(index_ + 1) / float(playable_ ? playable_ : frames.size()), ImVec2(-1, 5), "");
    const auto available = ImGui::GetContentRegionAvail();
    const float scale = std::min(available.x / rgb_.cols, (available.y - 48) / rgb_.rows);
    if (scale > 0) {
        ImGui::Image(reinterpret_cast<void*>(static_cast<intptr_t>(texture_)),
                     ImVec2(rgb_.cols * scale, rgb_.rows * scale));
    }
    ImGui::Text("Sensor time: %lld ns", static_cast<long long>(timing.timestampNs()));
    if (timing.exposureNs && timing.rollingSkewNs) {
        ImGui::Text("Exposure %.3f ms     Rolling skew %.3f ms",
                    *timing.exposureNs / 1e6, *timing.rollingSkewNs / 1e6);
    }
    if (playable_) {
        ImGui::Spacing();
        ImGui::SeparatorText("P1 data quality");
        ImGui::TextColored(report_.verdict() == "NO_GO" ? warning : accent, "%s", report_.verdict().c_str());
        if (!report_.info.euroc) {
            for (const auto& reason : report_.failures()) ImGui::BulletText("%s", reason.c_str());
            ImGui::TextWrapped("Confirm a 10 min underground drive at 5 km/h before proceeding to P2.");
        }
    }
    ImGui::EndChild();
    if (wide) ImGui::SameLine();
    ImGui::BeginChild("Quality", ImVec2(0, 0), true, ImGuiWindowFlags_HorizontalScrollbar);
    if (playable_) {
        renderQuality(report_);
    } else {
        ImGui::TextWrapped("Checking timing, IMU coverage, optical metadata, corners and line segments. "
                           "The report will be saved as quality_report.json in the session directory.");
    }
    ImGui::EndChild();
    ImGui::End();
}

}  // namespace vi_slam::ui
