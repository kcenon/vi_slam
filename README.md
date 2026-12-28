> [Offline feasibility prototype for underground parking](docs/parking_prototype_plan.md) is in development.

# VI-SLAM: Visual-Inertial SLAM System

> **Language:** **English** | [한국어](README.kr.md)

[![CI](https://github.com/kcenon/vi_slam/actions/workflows/ci.yml/badge.svg)](https://github.com/kcenon/vi_slam/actions/workflows/ci.yml)
[![codecov](https://codecov.io/gh/kcenon/vi_slam/branch/main/graph/badge.svg)](https://codecov.io/gh/kcenon/vi_slam)

A Visual-Inertial Simultaneous Localization and Mapping (VI-SLAM) system with Android sensor data collection and PC-based SLAM processing.

## System Architecture

```
┌─────────────────┐       Network        ┌─────────────────┐
│  Android Device │ ◄─────────────────► │   PC Client     │
│  - Camera2 API  │   (WebRTC/ZMQ)      │  - SLAM Backend │
│  - IMU Sensors  │                      │  - Visualization│
└─────────────────┘                      └─────────────────┘
```

## Project Structure

```
vi_slam/
├── android/      # Android app for sensor data collection (Camera2 / IMU)
├── pc_client/    # PC client (C++17 SLAM backend + Python utilities)
├── scripts/      # Build and setup scripts
├── docs/         # Documentation index, PRD, SRS, SDS, and framework guides
├── config/       # Android, PC client, and SLAM framework configs
├── docker/       # Docker development environment
├── vocab/        # Vocabulary download instructions
└── .github/      # GitHub Actions CI/CD workflows
```

## Prerequisites

- **Android App**: Android Studio Arctic Fox+, JDK 17, Android SDK 34, Gradle 8.x
- **PC Client**: CMake 3.16+, C++17 compiler (GCC 9+, Clang 10+, MSVC 2019+), Python 3.8+, OpenCV 4.5+, Eigen3
- **Optional Libraries**: ZeroMQ, Ceres Solver, ROS Noetic/Melodic (for ROS topic publishing)

## Building

### Android App

```bash
./scripts/build_android.sh
# or: cd android && ./gradlew build
# Output: android/app/build/outputs/apk/debug/app-debug.apk
```

### PC Client

```bash
./scripts/build_pc_client.sh Release
# or manual CMake:
mkdir -p build && cd build && cmake .. && make -j$(nproc)
# With ROS topic publishing (after sourcing /opt/ros/<distro>/setup.bash):
cmake -B build -DENABLE_ROS=ON && cmake --build build -j$(nproc)
```

### Python & Docker Environment

```bash
./scripts/setup_python_env.sh && source pc_client/python/venv/bin/activate
```

For containerized builds across platforms, see [docker/README.md](docker/README.md).

## Running & Configuration

1. Install the Android APK, grant camera/sensor permissions, configure target server address in `config/android_config.yaml`, and stream.
2. Start the PC client:

```bash
./pc_client/build/vi_slam_pc_client --config config/pc_client_config.yaml
```

Key settings in `config/pc_client_config.yaml` select the active SLAM backend (`slam.type`, `config_file`), thread count (`processing.num_threads`), and GPU acceleration (`processing.enable_gpu`).

## Testing & CI/CD

```bash
# PC client unit/integration tests
ctest --test-dir build --output-on-failure

# Android unit tests
cd android && ./gradlew test
```

GitHub Actions (`.github/workflows/ci.yml` and `.github/workflows/docs.yml`) automates Android/PC builds, tests, static analysis, and Doxygen API verification.

## ROS Integration (`-DENABLE_ROS=ON`)

Publishes camera pose (`/slam/pose`, `geometry_msgs/PoseStamped`), odometry (`/slam/odom`, `nav_msgs/Odometry`), and full path (`/slam/path`, `nav_msgs/Path`) using `map` (world) and `base_link` (sensor) frames. Run with `rosrun rviz rviz` displaying those topics under frame `map`.

## Supported SLAM Frameworks

| Framework | Status | Config File | Description |
|-----------|--------|-------------|-------------|
| VINS-Mono | Supported | `config/vins_mono.yaml` | Monocular visual-inertial SLAM |
| OpenVINS | Supported | `config/openvins.yaml` | Open-source VIO with MSCKF |
| ORB-SLAM3 | In Progress | `config/orbslam3.yaml` | Feature-based visual SLAM |
| Basalt | In Progress | `config/basalt.yaml` | Optical flow based VIO |

ORB-SLAM3 and VINS-Mono loop-closure vocabularies are downloaded separately via `./scripts/download_vocab.sh`; see [vocab/README.md](vocab/README.md).

## Documentation

- **API Reference**: Generate locally with `doxygen Doxyfile` and open `docs/api/html/index.html`.
- **Full Documentation Index**: [docs/README.md](docs/README.md)
- [Product Requirements Document (PRD)](docs/PRD.md) ([한국어](docs/PRD.kr.md))
- [Software Requirements Specification (SRS)](docs/SRS.md) ([한국어](docs/SRS.kr.md))
- [Software Design Specification (SDS)](docs/SDS.md) ([한국어](docs/SDS.kr.md))
- [Comprehensive Technical Analysis](docs/comprehensive_analysis.md) ([한국어](docs/comprehensive_analysis.kr.md))
- [Changelog](CHANGELOG.md)
- [Contributing Guidelines](CONTRIBUTING.md)

## License

This project is licensed under the MIT License - see the `LICENSE` file for details.
