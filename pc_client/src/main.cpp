#include <atomic>
#include <iostream>
#include <mutex>
#include <filesystem>
#include <stdexcept>
#include <vector>
#include <opencv2/opencv.hpp>
#include <Eigen/Core>
#include "offline/quality_report.hpp"
#include "offline/yaml.hpp"
#include "webrtc_receiver.hpp"
#include "common/logging.hpp"
#include "slam/slam_engine.hpp"
#include "slam/output/trajectory_exporter.hpp"
#include "slam/output/pointcloud_exporter.hpp"

#ifdef HAVE_VISUALIZER
#include "visualizer/gl_core.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "ui/offline_panel.hpp"
#include "visualizer/renderer.hpp"
#include "ui/connection_panel.hpp"
#include "ui/stats_panel.hpp"
#include "ui/framework_panel.hpp"
#include "ui/export_panel.hpp"
#include "ui/visualization_panel.hpp"
#include "ui/config_panel.hpp"
#include "visualizer/trajectory_renderer.hpp"
#include "visualizer/point_cloud_renderer.hpp"
#endif

namespace {

namespace fs = std::filesystem;
using namespace vi_slam;

struct Options {
    fs::path config;
    fs::path session;
    std::string framework = "vins_mono";
    std::string signalingUrl = "ws://localhost:8080";
    bool headless = false;
    bool help = false;
};

SLAMFrameworkType frameworkType(const std::string& name) {
    if (name == "vins_mono") return SLAMFrameworkType::VINS_MONO;
    if (name == "openvins") return SLAMFrameworkType::OPENVINS;
    if (name == "orbslam3") return SLAMFrameworkType::ORB_SLAM3;
    if (name == "basalt") return SLAMFrameworkType::BASALT;
    throw std::invalid_argument("Unknown SLAM framework: " + name);
}

Options parseOptions(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            options.help = true;
            return options;
        }
        if (arg == "--headless") {
            options.headless = true;
        } else if (arg == "--session" || arg == "--config") {
            auto& path = arg == "--session" ? options.session : options.config;
            if (!path.empty() || ++i >= argc || !*argv[i] || std::string(argv[i]).rfind("--", 0) == 0) {
                throw std::invalid_argument("Expected one path for " + arg);
            }
            path = argv[i];
        } else if (argc == 2 && (arg.rfind("ws://", 0) == 0 || arg.rfind("wss://", 0) == 0)) {
            options.signalingUrl = arg;
        } else {
            throw std::invalid_argument("Unknown argument: " + arg);
        }
    }
    if (options.config.empty()) {
        options.config = fs::path(argv[0]).parent_path() / "config/vins_mono.yaml";
        if (!fs::is_regular_file(options.config)) options.config = "config/vins_mono.yaml";
    }
    const auto yaml = offline::readYaml(options.config);
    const auto slam = yaml["slam"];
    if (!slam.empty()) {
        options.framework = slam["type"].string();
        const fs::path file = slam["config_file"].string();
        const auto parent = options.config.parent_path();
        options.config = parent / file;
        // The repository's pc_client_config.yaml uses paths relative to the project.
        if (!fs::is_regular_file(options.config)) options.config = parent.parent_path() / file;
        if (!fs::is_regular_file(options.config)) options.config = file;
        if (file.empty() || !fs::is_regular_file(options.config)) {
            throw std::invalid_argument("Missing slam.config_file: " + file.string());
        }
        const auto display = yaml["visualization"];
        if (display.isMap()) {
            const auto enabled = display["enable"];
            options.headless |= enabled.string() == "false" || (enabled.isInt() && int(enabled) == 0);
        }
    }
    return options;
}

void initializeEngine(SLAMEngine& engine, const std::string& framework,
                      const fs::path& config, const fs::path& calibration) {
    if (!engine.selectFramework(frameworkType(framework)) ||
        !engine.initialize(config.string()) || !engine.loadCalibration(calibration.string())) {
        throw std::runtime_error("Cannot initialize " + framework + " with " + config.string() +
                                 " and " + calibration.string());
    }
}

offline::QualityReport inspect(const fs::path& root, offline::OfflineSessionLoader& session,
                               SLAMEngine& engine, const offline::FrameCallback& preview = {}) {
    std::cout << "Inspecting " << session.frames().size() << " frames in " << root << std::endl;
    auto report = offline::analyzeSession(session, [&](size_t index, const cv::Mat& image) {
        for (const auto& sample : session.imuForFrame(index)) {
            engine.processIMU(sample);
        }
        engine.processImage(image, session.frames()[index].timestampNs());
        if (preview) preview(index, image);
        if ((index + 1) % 1000 == 0) {
            std::cout << "Analyzed " << index + 1 << " / " << session.frames().size() << std::endl;
        }
    });
    std::cout << report.summary() << std::flush;
    const auto output = root / "quality_report.json";
    report.writeJson(output);
    std::cout << "Report saved to " << output << std::endl;
    return report;
}

#ifdef HAVE_VISUALIZER

class Dashboard {
public:
    bool initialize() {
        visualizer::Renderer::Config config;
        config.title = "VI-SLAM PC Client Dashboard";
        if (!renderer_.initialize(config)) return false;

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        auto& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad;
#ifdef IMGUI_HAS_DOCK
        io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
#endif
        ImGui::StyleColorsDark();
        glfwReady_ = ImGui_ImplGlfw_InitForOpenGL(glfwGetCurrentContext(), true);
        glReady_ = glfwReady_ && ImGui_ImplOpenGL3_Init("#version 330");
        return glReady_;
    }

    ~Dashboard() {
        if (glReady_) ImGui_ImplOpenGL3_Shutdown();
        if (glfwReady_) ImGui_ImplGlfw_Shutdown();
        if (renderer_.isInitialized()) ImGui::DestroyContext();
    }

    bool closed() const { return renderer_.shouldClose(); }

    void begin() {
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
    }

    void present() {
        ImGui::Render();
        int width, height;
        glfwGetFramebufferSize(glfwGetCurrentContext(), &width, &height);
        glViewport(0, 0, width, height);
        renderer_.beginFrame();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        renderer_.endFrame();
    }

private:
    visualizer::Renderer renderer_;
    bool glfwReady_ = false;
    bool glReady_ = false;
};

void showSession(Dashboard& dashboard, const fs::path& root, offline::OfflineSessionLoader& session,
                 SLAMEngine& engine) {
    ui::OfflinePanel panel(session);
    double nextPreview = 0;
    const auto report = inspect(root, session, engine, [&](size_t index, const cv::Mat& image) {
        if (dashboard.closed()) {
            throw std::runtime_error("Session analysis cancelled");
        }
        if (glfwGetTime() >= nextPreview) {
            dashboard.begin();
            panel.preview(index, image);
            dashboard.present();
            nextPreview = glfwGetTime() + 0.1;
        }
    });
    panel.startPlayback(report);
    while (!dashboard.closed()) {
        dashboard.begin();
        panel.render();
        dashboard.present();
    }
}

#endif

}  // namespace

int main(int argc, char** argv) try {
    const auto options = parseOptions(argc, argv);
    if (options.help) {
        std::cout << "Usage: vi_slam_pc_client [--config <yaml>] [--session <recording_dir>] [--headless]\n"
                  << "A session writes quality_report.json and never starts a network receiver.\n";
        return 0;
    }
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

    vi_slam::SLAMEngine slamEngine;
    if (!options.session.empty()) {
        vi_slam::offline::OfflineSessionLoader session(options.session);
        initializeEngine(slamEngine, options.framework, options.config, session.calibrationPath());
#ifdef HAVE_VISUALIZER
        if (!options.headless) {
            Dashboard dashboard;
            if (dashboard.initialize()) {
                showSession(dashboard, options.session, session, slamEngine);
                return 0;
            }
            std::cerr << "No display available. Continuing with console diagnostics.\n";
        }
#endif
        inspect(options.session, session, slamEngine);
        return 0;
    }

    // Outside a recording the repository's adapter YAML embeds its intrinsics.
    initializeEngine(slamEngine, options.framework, options.config, options.config);
    if (options.headless) return 0;
    std::string signalingUrl = options.signalingUrl;

#ifdef HAVE_VISUALIZER
    Dashboard dashboard;
    if (!dashboard.initialize()) return 1;

    // Initialize WebRTC receiver
    std::cout << "\nInitializing WebRTC receiver..." << std::endl;
    vi_slam::WebRTCReceiver receiver;

    if (!receiver.initialize()) {
        std::cerr << "Failed to initialize WebRTC receiver" << std::endl;
        return 1;
    }

    // Initialize thread-safe counters and SLAM backend
    std::atomic<int> frameCount{0};
    std::atomic<int> imuCount{0};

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

    bool connected = false;
    bool showDemoWindow = false;
    bool showMainWindow = true;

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

    frameworkPanel.setSelectedFramework(options.framework);
    // Set up framework panel callbacks
    frameworkPanel.setFrameworkChangeCallback([&slamEngine, &options](const std::string& frameworkId) {
        const auto config = options.config.parent_path() / (frameworkId + ".yaml");
        try {
            initializeEngine(slamEngine, frameworkId, config, config);
        } catch (const std::exception& e) {
            std::cerr << e.what() << std::endl;
        }
    });

    frameworkPanel.setConfigApplyCallback([&slamEngine](const std::string& frameworkId,
                                                        const std::map<std::string, std::string>& config) {
        std::cout << "Applying configuration for: " << frameworkId << std::endl;
        auto it = config.find("configPath");
        if (it != config.end() && !it->second.empty()) {
            try {
                initializeEngine(slamEngine, frameworkId, it->second, it->second);
            } catch (const std::exception& e) {
                std::cerr << e.what() << std::endl;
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
    while (!dashboard.closed()) {
        dashboard.begin();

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
        configPanel.update();
        connected = receiver.isConnected();

        visualizationPanel.update();

        // Show Dear ImGui demo window
        if (showDemoWindow) {
            ImGui::ShowDemoWindow(&showDemoWindow);
        }

        // UI panels
        connectionPanel.render(receiver, signalingUrl);
        statsPanel.render(receiver, currentFrames, currentImu);
        frameworkPanel.render();
        exportPanel.render();
        visualizationPanel.render(slamEngine.getStatus() == vi_slam::TrackingStatus::TRACKING);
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
            ImGui::Text("FPS: %.1f", ImGui::GetIO().Framerate);

            ImGui::Separator();

            // Demo window toggle
            ImGui::Checkbox("Show ImGui Demo Window", &showDemoWindow);

            ImGui::End();
        }

        dashboard.present();
    }

    // Cleanup
    std::cout << "\nCleaning up..." << std::endl;
    if (connected) {
        receiver.disconnect();
    }

    visualizationPanel.shutdown();

    std::cout << "Done." << std::endl;
    return 0;

#else
    std::cout << "Visualizer: Not available (rebuild with GLFW support)" << std::endl;
    if (argc > 1 && argv[1][0] == '-') return 0;
    std::cout << "\nInitializing WebRTC receiver..." << std::endl;

    // Fallback to console mode with SLAMEngine wired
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
} catch (const std::exception& e) {
    std::cerr << "PC client: " << e.what() << std::endl;
    return 1;
}
