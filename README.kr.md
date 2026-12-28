> [지하 주차장 오프라인 타당성 검증 프로토타입](docs/parking_prototype_plan.kr.md)을 개발 중입니다.

# VI-SLAM: Visual-Inertial SLAM 시스템

> **Language:** [English](README.md) | **한국어**

[![CI](https://github.com/kcenon/vi_slam/actions/workflows/ci.yml/badge.svg)](https://github.com/kcenon/vi_slam/actions/workflows/ci.yml)
[![codecov](https://codecov.io/gh/kcenon/vi_slam/branch/main/graph/badge.svg)](https://codecov.io/gh/kcenon/vi_slam)

Android 모바일 센서 수집 앱과 PC 기반 C++ SLAM 백엔드를 결합한 Visual-Inertial SLAM (VI-SLAM) 시스템입니다.

## 시스템 아키텍처

```
┌─────────────────┐       Network        ┌─────────────────┐
│  Android 기기    │ ◄─────────────────► │   PC 클라이언트  │
│  - Camera2 API  │   (WebRTC/ZMQ)      │  - SLAM 백엔드  │
│  - IMU 센서      │                      │  - 시각화        │
└─────────────────┘                      └─────────────────┘
```

## 프로젝트 구조

```
vi_slam/
├── android/      # Android 센서 데이터 수집 앱 (Camera2 / IMU)
├── pc_client/    # PC 클라이언트 (C++17 SLAM 백엔드 + Python 유틸리티)
├── scripts/      # 빌드 및 환경 구성 스크립트
├── docs/         # 문서 색인, PRD, SRS, SDS 및 프레임워크 가이드
├── config/       # Android, PC 클라이언트, SLAM 프레임워크 설정
├── docker/       # Docker 개발 환경
├── vocab/        # 루프 클로저 vocabulary 내려받기 안내
└── .github/      # GitHub Actions CI/CD 워크플로
```

## 사전 요구사항

- **Android 앱**: Android Studio Arctic Fox+, JDK 17, Android SDK 34, Gradle 8.x
- **PC 클라이언트**: CMake 3.16+, C++17 컴파일러(GCC 9+, Clang 10+, MSVC 2019+), Python 3.8+, OpenCV 4.5+, Eigen3
- **선택 라이브러리**: ZeroMQ, Ceres Solver, ROS Noetic/Melodic (ROS 토픽 발행용)

## 빌드

### Android 앱

```bash
./scripts/build_android.sh
# 또는: cd android && ./gradlew build
# 출력 경로: android/app/build/outputs/apk/debug/app-debug.apk
```

### PC 클라이언트

```bash
./scripts/build_pc_client.sh Release
# 또는 수동 CMake 빌드:
mkdir -p build && cd build && cmake .. && make -j$(nproc)
# ROS 토픽 발행 활성화 시 (/opt/ros/<distro>/setup.bash 적용 후):
cmake -B build -DENABLE_ROS=ON && cmake --build build -j$(nproc)
```

### Python 및 Docker 환경

```bash
./scripts/setup_python_env.sh && source pc_client/python/venv/bin/activate
```

컨테이너 기반 빌드 환경은 [docker/README.md](docker/README.md)를 참고하세요.

## 실행 및 설정

1. Android APK를 설치하고 카메라/센서 권한을 허용한 뒤 `config/android_config.yaml`에 서버 주소를 설정해 스트리밍합니다.
2. PC 클라이언트를 실행합니다:

```bash
./pc_client/build/vi_slam_pc_client --config config/pc_client_config.yaml
```

`config/pc_client_config.yaml`에서 SLAM 백엔드(`slam.type`, `config_file`), 스레드 수(`processing.num_threads`), GPU 가속(`processing.enable_gpu`)을 지정합니다.

## 테스트 및 CI/CD

```bash
# PC 클라이언트 테스트
ctest --test-dir build --output-on-failure

# Android 단위 테스트
cd android && ./gradlew test
```

GitHub Actions(`.github/workflows/ci.yml`, `.github/workflows/docs.yml`)에서 Android/PC 빌드, 테스트, 정적 분석, Doxygen 문서 검증을 수행합니다.

## ROS 연동 (`-DENABLE_ROS=ON`)

월드 좌표계 `map` 및 센서 좌표계 `base_link` 기준으로 카메라 포즈(`/slam/pose`, `geometry_msgs/PoseStamped`), 오도메트리(`/slam/odom`, `nav_msgs/Odometry`), 전체 궤적(`/slam/path`, `nav_msgs/Path`)을 발행합니다.

## 지원 SLAM 프레임워크

| 프레임워크 | 상태 | 설정 파일 | 설명 |
|------------|------|-----------|------|
| VINS-Mono | Supported | `config/vins_mono.yaml` | 단안 Visual-Inertial SLAM |
| OpenVINS | Supported | `config/openvins.yaml` | MSCKF 기반 오픈소스 VIO |
| ORB-SLAM3 | In Progress | `config/orbslam3.yaml` | 특징점 기반 Visual SLAM |
| Basalt | In Progress | `config/basalt.yaml` | Optical flow 기반 VIO |

ORB-SLAM3 및 VINS-Mono 루프 클로저 vocabulary는 `./scripts/download_vocab.sh`로 내려받으며, 상세 내용은 [vocab/README.md](vocab/README.md)에 있습니다.

## 문서

- **API 레퍼런스**: `doxygen Doxyfile` 실행 후 `docs/api/html/index.html`에서 로컬로 확인합니다.
- **전체 문서 색인**: [docs/README.md](docs/README.md)
- [제품 요구사항 명세서 (PRD)](docs/PRD.md) ([한국어](docs/PRD.kr.md))
- [소프트웨어 요구사항 명세서 (SRS)](docs/SRS.md) ([한국어](docs/SRS.kr.md))
- [소프트웨어 설계 명세서 (SDS)](docs/SDS.md) ([한국어](docs/SDS.kr.md))
- [종합 기술 분석](docs/comprehensive_analysis.md) ([한국어](docs/comprehensive_analysis.kr.md))
- [변경 이력 (Changelog)](CHANGELOG.md)
- [기여 가이드 (Contributing)](CONTRIBUTING.md)

## 라이선스

MIT License를 따라 배포되며, 자세한 내용은 저장소의 `LICENSE` 파일을 참고하세요.
