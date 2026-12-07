#include <atomic>
#include <iostream>
#include <mutex>
#include <vector>
#include <opencv2/opencv.hpp>
#include <Eigen/Core>
#include "webrtc_receiver.hpp"
#include "common/logging.hpp"
#include "slam/slam_engine.hpp"
#include "slam/output/trajectory_exporter.hpp"
#include "slam/output/pointcloud_exporter.hpp"

#ifdef HAVE_VISUALIZER
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "ui/connection_panel.hpp"
#include "ui/stats_panel.hpp"
#include "ui/framework_panel.hpp"
#include "ui/export_panel.hpp"
#include "ui/visualization_panel.hpp"
#include "ui/config_panel.hpp"
#include "visualizer/trajectory_renderer.hpp"
#include "visualizer/point_cloud_renderer.hpp"
#endif

static void glfwErrorCallback(int error, const char* description) {
    std::cerr << "GLFW Error " << error << ": " << description << std::endl;
}

int main(int argc, char** argv) {
    std::cout << "VI-SLAM PC Client" << std::endl;
    std::cout << "OpenCV version: " << CV_VERSION << std::endl;
    std::cout << "Eigen version: " << EIGEN_WORLD_VERSION << "."
              << EIGEN_MAJOR_VERSION << "." << EIGEN_MINOR_VERSION << std::endl;

#ifdef HAVE_CERES
    std::cout << "Ceres Solver: Available" << std::endl;
#else
    std::cout << "Ceres Solver: Not available" << std::endl;
#endif

#ifdef HAVE_ZMQ
    std::cout << "ZeroMQ: Available" << std::endl;
#else
    std::cout << "ZeroMQ: Not available" << std::endl;
#endif

#ifdef HAVE_VISUALIZER
    std::cout << "Visualizer: Available" << std::endl;

    // Setup GLFW
    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return 1;
    }

    // GL 3.3 + GLSL 330
    const char* glsl_version = "#version 330";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    // Create window
    GLFWwindow* window = glfwCreateWindow(1280, 720, "VI-SLAM PC Client Dashboard", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;
#ifdef IMGUI_HAS_DOCK
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
#endif

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glsl_version);

    std::cout << "\nDear ImGui initialized successfully" << std::endl;
    std::cout << "ImGui version: " << IMGUI_VERSION << std::endl;

    // Initialize WebRTC receiver
    std::cout << "\nInitializing WebRTC receiver..." << std::endl;
    vi_slam::WebRTCReceiver receiver;

    if (!receiver.initialize()) {
        std::cerr << "Failed to initialize WebRTC receiver" << std::endl;
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    // Initialize thread-safe counters and SLAM backend
    std::atomic<int> frameCount{0};
    std::atomic<int> imuCount{0};
    vi_slam::SLAMEngine slamEngine;
    slamEngine.selectFramework(vi_slam::SLAMFrameworkType::VINS_MONO);

    std::mutex trajectoryMutex;
    std::vector<vi_slam::Pose6DoF> trajectoryHistory;
    std::atomic<bool> visualizationDirty{false};
    slamEngine.setPoseCallback([&trajectoryMutex, &trajectoryHistory, &visualizationDirty](const vi_slam::Pose6DoF& pose) {
        if (pose.valid) {
            std::lock_guard<std::mutex> lock(trajectoryMutex);
            trajectoryHistory.push_back(pose);
            visualizationDirty.store(true);
        }
    });

    // Default signaling URL or from command line
    std::string signalingUrl = "ws://localhost:8080";
    if (argc > 1) {
        signalingUrl = argv[1];
    }

    bool connected = false;
    bool showDemoWindow = true;
    bool showMainWindow = true;
    ImVec4 clearColor = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);

    // Initialize UI panels
    vi_slam::ui::ConnectionPanel connectionPanel;
    vi_slam::ui::StatsPanel statsPanel;
    vi_slam::ui::FrameworkPanel frameworkPanel;
    vi_slam::ui::ExportPanel exportPanel;
    vi_slam::ui::VisualizationPanel visualizationPanel;
    vi_slam::ui::ConfigPanel configPanel;

    // Initialize visualization panel
    if (!visualizationPanel.initialize()) {
        std::cerr << "Failed to initialize visualization panel" << std::endl;
        // Continue without visualization
    }

    // Set up framework panel callbacks
    frameworkPanel.setFrameworkChangeCallback([&slamEngine](const std::string& frameworkId) {
        std::cout << "Framework changed to: " << frameworkId << std::endl;
        vi_slam::SLAMFrameworkType type = vi_slam::SLAMFrameworkType::VINS_MONO;
        if (frameworkId == "openvins") {
            type = vi_slam::SLAMFrameworkType::OPENVINS;
        } else if (frameworkId == "orbslam3") {
            type = vi_slam::SLAMFrameworkType::ORB_SLAM3;
        } else if (frameworkId == "basalt") {
            type = vi_slam::SLAMFrameworkType::BASALT;
        }
        if (!slamEngine.selectFramework(type)) {
            std::cerr << "Failed to switch SLAM framework to: " << frameworkId << std::endl;
        }
    });

    frameworkPanel.setConfigApplyCallback([&slamEngine](const std::string& frameworkId,
                                                        const std::map<std::string, std::string>& config) {
        std::cout << "Applying configuration for: " << frameworkId << std::endl;
        auto it = config.find("configPath");
        if (it != config.end() && !it->second.empty()) {
            if (!slamEngine.initialize(it->second)) {
                std::cerr << "Failed to initialize SLAM engine with: " << it->second << std::endl;
            }
        }
    });

    // Set up configuration panel callback
    configPanel.setApplyCallback([&connectionPanel](const vi_slam::config::Settings& settings) {
        const std::string theme = settings.getString("display.theme");
        if (theme == "light") {
            ImGui::StyleColorsLight();
        } else if (theme == "classic") {
            ImGui::StyleColorsClassic();
        } else {
            ImGui::StyleColorsDark();
        }

        connectionPanel.setAutoReconnect(settings.getBool("network.auto_reconnect"));

        const std::string logLevel = settings.getString("advanced.log_level");
        vi_slam::Logger::instance().setLevel(vi_slam::stringToLogLevel(logLevel));

        std::cout << "Configuration applied (theme=" << theme
                  << ", log_level=" << logLevel << ")" << std::endl;
    });

    // Set up export panel callback
    exportPanel.setExportCallback([&slamEngine, &trajectoryMutex, &trajectoryHistory](
                                     vi_slam::ui::ExportPanel::ExportFormat format,
                                     vi_slam::ui::ExportPanel::ExportScope scope,
                                     const std::string& filepath,
                                     std::atomic<float>& progress,
                                     std::atomic<bool>& cancelled) -> bool {
        if (cancelled) {
            return false;
        }

        progress = 0.1f;
        bool success = true;

        if (scope == vi_slam::ui::ExportPanel::ExportScope::TRAJECTORY_ONLY ||
            scope == vi_slam::ui::ExportPanel::ExportScope::FULL_MAP) {
            std::vector<vi_slam::Pose6DoF> posesCopy;
            {
                std::lock_guard<std::mutex> lock(trajectoryMutex);
                posesCopy = trajectoryHistory;
            }

            if (cancelled) {
                return false;
            }

            if (format == vi_slam::ui::ExportPanel::ExportFormat::KITTI) {
                success = vi_slam::output::TrajectoryExporter::exportKITTI(filepath, posesCopy);
            } else {
                success = vi_slam::output::TrajectoryExporter::exportTUM(filepath, posesCopy);
            }
            progress = 0.6f;
        }

        if (success && !cancelled &&
            (scope == vi_slam::ui::ExportPanel::ExportScope::MAP_POINTS_ONLY ||
             scope == vi_slam::ui::ExportPanel::ExportScope::FULL_MAP)) {
            std::string plyPath = (scope == vi_slam::ui::ExportPanel::ExportScope::FULL_MAP)
                                      ? (filepath + ".ply")
                                      : filepath;
            auto mapPoints = slamEngine.getMapPoints();
            success = vi_slam::output::PointCloudExporter::exportPLY(plyPath, mapPoints);
        }

        if (cancelled) {
            return false;
        }

        progress = success ? 1.0f : 0.0f;
        return success;
    });

    // Set up callbacks after panels are initialized
    receiver.setVideoCallback([&frameCount, &statsPanel, &slamEngine](const cv::Mat& frame, int64_t timestamp) {
        int count = ++frameCount;
        // Estimate frame size (width * height * channels)
        size_t frameSize = frame.total() * frame.elemSize();
        statsPanel.recordFrame(frameSize);
        slamEngine.processImage(frame, timestamp);

        if (count % 30 == 0) {  // Print every 30 frames
            std::cout << "Received frame: " << frame.cols << "x" << frame.rows
                      << " at " << timestamp << std::endl;
        }
    });

    receiver.setIMUCallback([&imuCount, &statsPanel, &slamEngine](const vi_slam::IMUSample& imu) {
        int count = ++imuCount;
        // IMU sample size (6 floats + 1 int64_t timestamp)
        size_t imuSize = sizeof(float) * 6 + sizeof(int64_t);
        statsPanel.recordIMUSample(imuSize);
        slamEngine.processIMU(imu);

        if (count % 100 == 0) {  // Print every 100 samples
            std::cout << "Received IMU: acc=(" << imu.accX() << ", " << imu.accY()
                      << ", " << imu.accZ() << ") gyro=(" << imu.gyroX() << ", "
                      << imu.gyroY() << ", " << imu.gyroZ() << ")" << std::endl;
        }
    });

    std::cout << "\nEntering main loop. Close window to exit." << std::endl;

    // Main loop
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        // Sync new SLAM trajectory & map points to 3D visualizer on the OpenGL thread
        if (visualizationPanel.isInitialized() && visualizationDirty.exchange(false)) {
            if (auto* trajRenderer = visualizationPanel.getTrajectoryRenderer()) {
                std::vector<vi_slam::visualizer::TrajectoryRenderer::Pose> renderPoses;
                {
                    std::lock_guard<std::mutex> lock(trajectoryMutex);
                    renderPoses.reserve(trajectoryHistory.size());
                    for (const auto& p : trajectoryHistory) {
                        vi_slam::visualizer::TrajectoryRenderer::Pose rp;
                        rp.transform = Eigen::Isometry3d::Identity();
                        rp.transform.translation() = p.position;
                        if (p.orientation.norm() > 1e-9) {
                            rp.transform.linear() = p.orientation.normalized().toRotationMatrix();
                        }
                        rp.trackingQuality = 1.0f;
                        renderPoses.push_back(rp);
                    }
                }
                trajRenderer->updateTrajectory(renderPoses);
            }

            if (auto* pcRenderer = visualizationPanel.getPointCloudRenderer()) {
                auto mapPoints = slamEngine.getMapPoints();
                std::vector<Eigen::Vector3d> positions;
                std::vector<Eigen::Vector3f> colors;
                positions.reserve(mapPoints.size());
                colors.reserve(mapPoints.size());
                for (const auto& mp : mapPoints) {
                    positions.push_back(mp.position);
                    colors.emplace_back(mp.color(0) / 255.0f, mp.color(1) / 255.0f, mp.color(2) / 255.0f);
                }
                pcRenderer->updatePointCloud(positions, colors);
            }
        }

        // Update UI panels state
        connectionPanel.update(receiver, signalingUrl);
        statsPanel.update();
        const int currentFrames = frameCount.load();
        const int currentImu = imuCount.load();
        statsPanel.updateRates(currentFrames, currentImu);
        frameworkPanel.update();
        exportPanel.update();
        visualizationPanel.update();
        configPanel.update();
        connected = receiver.isConnected();

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Show Dear ImGui demo window
        if (showDemoWindow) {
            ImGui::ShowDemoWindow(&showDemoWindow);
        }

        // UI panels
        connectionPanel.render(receiver, signalingUrl);
        statsPanel.render(receiver, currentFrames, currentImu);
        frameworkPanel.render();
        exportPanel.render();
        visualizationPanel.render();
        configPanel.render();

        // Main dashboard window
        if (showMainWindow) {
            ImGui::Begin("VI-SLAM PC Client Dashboard", &showMainWindow);

            ImGui::Text("Welcome to VI-SLAM PC Client!");
            ImGui::Separator();

            // Statistics section
            ImGui::Text("Statistics");
            ImGui::Text("Frames received: %d", currentFrames);
            ImGui::Text("IMU samples received: %d", currentImu);
            ImGui::Text("FPS: %.1f", io.Framerate);

            ImGui::Separator();

            // Demo window toggle
            ImGui::Checkbox("Show ImGui Demo Window", &showDemoWindow);

            ImGui::End();
        }

        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(clearColor.x * clearColor.w, clearColor.y * clearColor.w,
                     clearColor.z * clearColor.w, clearColor.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    // Cleanup
    std::cout << "\nCleaning up..." << std::endl;
    if (connected) {
        receiver.disconnect();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    std::cout << "Done." << std::endl;
    return 0;

#else
    std::cout << "Visualizer: Not available (rebuild with GLFW support)" << std::endl;
    std::cout << "\nInitializing WebRTC receiver..." << std::endl;

    // Fallback to console mode with SLAMEngine wired
    vi_slam::SLAMEngine slamEngine;
    slamEngine.selectFramework(vi_slam::SLAMFrameworkType::VINS_MONO);
    vi_slam::WebRTCReceiver receiver;

    if (!receiver.initialize()) {
        std::cerr << "Failed to initialize WebRTC receiver" << std::endl;
        return 1;
    }

    std::atomic<int> consoleFrameCount{0};
    std::atomic<int> consoleImuCount{0};

    receiver.setVideoCallback([&consoleFrameCount, &slamEngine](const cv::Mat& frame, int64_t timestamp) {
        slamEngine.processImage(frame, timestamp);
        if (++consoleFrameCount % 30 == 0) {
            std::cout << "Received frame: " << frame.cols << "x" << frame.rows
                      << " at " << timestamp << std::endl;
        }
    });

    receiver.setIMUCallback([&consoleImuCount, &slamEngine](const vi_slam::IMUSample& imu) {
        slamEngine.processIMU(imu);
        if (++consoleImuCount % 100 == 0) {
            std::cout << "Received IMU: acc=(" << imu.accX() << ", " << imu.accY()
                      << ", " << imu.accZ() << ") gyro=(" << imu.gyroX() << ", "
                      << imu.gyroY() << ", " << imu.gyroZ() << ")" << std::endl;
        }
    });

    std::string signalingUrl = "ws://localhost:8080";
    if (argc > 1) {
        signalingUrl = argv[1];
    }

    std::cout << "Connecting to signaling server: " << signalingUrl << std::endl;
    if (!receiver.connect(signalingUrl)) {
        std::cerr << "Failed to connect" << std::endl;
        return 1;
    }

    std::cout << "Connected! Press Enter to stop..." << std::endl;
    std::cin.get();

    std::cout << "Disconnecting..." << std::endl;
    receiver.disconnect();

    std::cout << "Done." << std::endl;
    return 0;
#endif
}
