#pragma once

#include "offline/quality_report.hpp"

namespace vi_slam::ui {

// All texture operations run on the dashboard's current OpenGL context.
class OfflinePanel {
public:
    explicit OfflinePanel(offline::OfflineSessionLoader& session);
    ~OfflinePanel();
    OfflinePanel(const OfflinePanel&) = delete;
    OfflinePanel& operator=(const OfflinePanel&) = delete;

    void preview(size_t index, const cv::Mat& image);
    void startPlayback(const offline::QualityReport& report);
    void render();

private:
    void upload(const cv::Mat& image);
    void restart();
    void advance();
    void controls();

    offline::OfflineSessionLoader& session_;
    unsigned int texture_ = 0;
    cv::Mat rgb_;
    size_t index_ = 0;
    size_t playable_ = 0;
    offline::QualityReport report_;
    bool playing_ = false;
    double nextTime_ = 0;
};

}  // namespace vi_slam::ui
