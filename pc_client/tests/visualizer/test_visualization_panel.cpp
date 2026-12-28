#include "ui/visualization_panel.hpp"
#include "ui/offline_panel.hpp"
#include "../../../tests/offline_fixture.hpp"
#include "visualizer/gl_core.hpp"
#include "visualizer/point_cloud_renderer.hpp"
#include "visualizer/renderer.hpp"
#include "visualizer/trajectory_renderer.hpp"
#include "imgui.h"
#include <gtest/gtest.h>

namespace vi_slam {

TEST(VisualizationPanel, RendersCoreGeometryWithoutTakingOverHostContext) {
    visualizer::Renderer host;
    if (!host.initialize({})) {
        GTEST_SKIP() << "A display with OpenGL 3.3 is required";
    }
    GLFWwindow* window = glfwGetCurrentContext();
    ASSERT_NE(window, nullptr);
    ui::VisualizationPanel panel;
    ASSERT_TRUE(panel.initialize());
    ASSERT_EQ(glfwGetCurrentContext(), window);
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(900, 700);
    io.Fonts->Build();

    panel.getPointCloudRenderer()->updatePointCloud({Eigen::Vector3d::Zero()});
    auto pose = Eigen::Isometry3d::Identity();
    const visualizer::TrajectoryRenderer::Pose first{pose, 1.0f};
    pose.translation().x() = 0.4;
    panel.getTrajectoryRenderer()->updateTrajectory({first, {pose, 0.9f}});
    GLuint fbo;
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo);
    glViewport(3, 4, 320, 240);
    glDisable(GL_DEPTH_TEST);
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
    for (float width : {500.0f, 600.0f}) {
        ImGui::NewFrame();
        ImGui::SetNextWindowSize(ImVec2(width, 400));
        panel.update();
        panel.render();
        ImGui::Render();
        EXPECT_GT(ImGui::GetDrawData()->TotalVtxCount, 0);
        EXPECT_EQ(glfwGetCurrentContext(), window);
        GLint viewport[4], bound;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &bound);
        glGetIntegerv(GL_VIEWPORT, viewport);
        EXPECT_EQ(static_cast<GLuint>(bound), fbo);
        EXPECT_EQ(viewport[0], 3);
        EXPECT_EQ(viewport[2], 320);
        EXPECT_FALSE(glIsEnabled(GL_DEPTH_TEST));
        EXPECT_EQ(glGetError(), GL_NO_ERROR);
    }
    glDeleteFramebuffers(1, &fbo);
    panel.shutdown();
    EXPECT_EQ(glfwGetCurrentContext(), window);
    EXPECT_EQ(glGetError(), GL_NO_ERROR);
    ImGui::DestroyContext();
}

TEST(VisualizationPanel, PreviewsAndRewindsRecordedFramesInTheSameContext) {
    testing::SessionFiles files;
    files.writeEuroc();
    offline::OfflineSessionLoader session(files.root);
    visualizer::Renderer host;
    if (!host.initialize({})) {
        GTEST_SKIP() << "A display with OpenGL 3.3 is required";
    }
    auto* window = glfwGetCurrentContext();
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.Fonts->Build();
    {
        ui::OfflinePanel panel(session);
        io.DisplaySize = ImVec2(1280, 720);
        const auto report = offline::analyzeSession(session, [&](size_t index, const cv::Mat& image) {
            ImGui::NewFrame();
            panel.preview(index, image);
            ImGui::Render();
            EXPECT_EQ(glGetError(), GL_NO_ERROR);
        });
        panel.startPlayback(report);
        for (float width : {1280.0f, 720.0f}) {
            io.DisplaySize = ImVec2(width, 720);
            ImGui::NewFrame();
            panel.render();
            ImGui::Render();
            EXPECT_GT(ImGui::GetDrawData()->TotalVtxCount, 0);
            EXPECT_EQ(glfwGetCurrentContext(), window);
            EXPECT_EQ(glGetError(), GL_NO_ERROR);
        }
        cv::Mat next;
        EXPECT_TRUE(session.readImage(next));
        EXPECT_EQ(cv::mean(next)[0], 10);
    }
    ImGui::DestroyContext();
}

}  // namespace vi_slam
