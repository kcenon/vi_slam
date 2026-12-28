#include "visualizer/status_overlay.hpp"
#include "imgui.h"
#include <sstream>
#include <iomanip>
#include <chrono>

namespace vi_slam {
namespace visualizer {

StatusOverlay::StatusOverlay()
    : initialized_(false), lastRenderTime_(0.0) {
}

StatusOverlay::~StatusOverlay() {
    shutdown();
}

bool StatusOverlay::initialize(const Config& config) {
    if (initialized_) {
        return true;
    }

    config_ = config;
    initialized_ = true;

    return true;
}

void StatusOverlay::shutdown() {
    if (!initialized_) {
        return;
    }

    initialized_ = false;
}

void StatusOverlay::updateMetrics(const Metrics& metrics) {
    currentMetrics_ = metrics;
    formatMetrics();
}

void StatusOverlay::formatMetrics() {
    // Format FPS
    std::ostringstream fpsStream;
    fpsStream << "FPS: " << std::fixed << std::setprecision(1) << currentMetrics_.fps;
    fpsText_ = fpsStream.str();

    // Format tracking status
    trackingText_ = "Tracking: ";
    trackingText_ += (currentMetrics_.trackingState == TrackingState::Tracking) ? "OK" : "Lost";

    pointCountText_ = "Points: " + std::to_string(currentMetrics_.pointCount);

    // Format keyframe count
    std::ostringstream kfStream;
    kfStream << "Poses: " << currentMetrics_.keyframeCount;
    keyframeText_ = kfStream.str();

    // Format camera position
    std::ostringstream poseStream;
    poseStream << "View X: " << std::fixed << std::setprecision(2) << currentMetrics_.cameraPosition.x()
               << " Y: " << currentMetrics_.cameraPosition.y()
               << " Z: " << currentMetrics_.cameraPosition.z();
    poseText_ = poseStream.str();
}

void StatusOverlay::render(int windowWidth, int windowHeight) {
    if (!initialized_ || !config_.visible || !ImGui::GetCurrentContext()) {
        return;
    }

    auto startTime = std::chrono::high_resolution_clock::now();

    // The preceding ImGui image defines the viewport, including window offsets.
    const ImVec2 origin = ImGui::GetItemRectMin();
    ImGui::GetWindowDrawList()->PushClipRect(
        origin, ImVec2(origin.x + windowWidth, origin.y + windowHeight), true);
    float y = origin.y + config_.yPosition;
    float x = origin.x + config_.xPosition;

    // Render FPS
    renderText(fpsText_, x, y, config_.neutralColor);
    y += config_.lineSpacing;

    // Render tracking status (color-coded)
    Eigen::Vector4f trackingColor = (currentMetrics_.trackingState == TrackingState::Tracking)
                                    ? config_.goodColor : config_.badColor;
    renderText(trackingText_, x, y, trackingColor);
    y += config_.lineSpacing;

    // Render point count
    renderText(pointCountText_, x, y, config_.neutralColor);
    y += config_.lineSpacing;

    // Render keyframe count
    renderText(keyframeText_, x, y, config_.neutralColor);
    y += config_.lineSpacing;

    // Render camera position
    renderText(poseText_, x, y, config_.neutralColor);

    ImGui::GetWindowDrawList()->PopClipRect();

    auto endTime = std::chrono::high_resolution_clock::now();
    lastRenderTime_ = std::chrono::duration<double, std::milli>(endTime - startTime).count();
}

void StatusOverlay::renderText(const std::string& text, float x, float y,
                                const Eigen::Vector4f& color) {
    const auto rgba = ImGui::ColorConvertFloat4ToU32(ImVec4(color.x(), color.y(), color.z(), color.w()));
    ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), static_cast<float>(config_.fontSize),
                                        ImVec2(x, y), rgba, text.c_str());
}

void StatusOverlay::toggleVisibility() {
    config_.visible = !config_.visible;
}

} // namespace visualizer
} // namespace vi_slam
