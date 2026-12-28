# 지하 주차장 빈 공간 형상 인지 프로토타입 타당성 검증 계획

> **언어:** [English](parking_prototype_plan.md) | **한국어**

| 항목 | 내용 |
|---|---|
| 문서 버전 | `1.0.0` |
| 작성일 | `2026-12-28` |
| 상태 | 초안(`Draft`) |
| 대상 범위 | 오프라인 저장-전송-분석 타당성 검증 프로토타입 |

---

## 1. 개요 및 확정 전제 조건

본 문서는 현행 `vi_slam` 저장소의 런타임 결함과 지하 주차장 환경의 물리적 한계를 바탕으로, **일반 스마트폰 카메라·관성측정장치(`IMU`) 데이터를 로컬에 저장한 뒤 개인용 컴퓨터(`PC`)로 개별 전송해 오프라인 분석하는 보수적 타당성 검증 프로토타입**의 개발 및 판정 계획을 정의한다.

최종 목표는 차량 내 개인용 컴퓨터와 유선 케이블(`USB`)로 연결된 실시간 빈 주차 공간 형상 인지 시스템이나, 프로토타입 단계에서는 네트워크 지연·연결 끊김·인코딩 변수를 완전히 배제하고 **센서 데이터 품질과 알고리즘 가능성(`Go / No-Go`)을 먼저 검증**한다.

### 확정된 운용 조건

| 항목 | 확정 조건 | 설계상 함의 |
|---|---|---|
| 목표 산출물 | 주차구역 확인을 위한 **빈 공간 형상 인지** | 카메라 궤적만이 아니라 진입 가능한 빈 주차면의 유효 폭·깊이 및 점유 경계 형상 추출이 필수 |
| 대상 환경 | **실내 지하 주차장 전용** | 위성항법(`GNSS`) 수신 불가, 철근·차량 금속에 의한 자력계 왜곡, 저조도(`30~150 lux`), `60Hz` 전원 기반 `LED` 플리커, 차량 전조등 이동 광원, 유광 에폭시 코팅 바닥 정반사, 돌출 콘크리트 기둥 및 카스토퍼 존재 |
| 플랫폼 및 거치 | 일반 안드로이드(`Android`) 스마트폰 + 자동차 고정 거치 | 라이다(`LiDAR`)·비행시간(`ToF`) 등 특수 깊이 센서 미탑재, 차량 장착 높이(`H_cam`) 고정, 엔진·노면 진동 유입 |
| 이동 속도 및 거리 | 시속 약 `5 km/h`(`1.39 m/s`) 서행, 수십~수백 미터 이동 | 등속 평면 주행에 따른 단안 스케일 관측성 저하 대응 필요 |
| 경로 및 인프라 제약 | **폐곡선(재방문 루프 클로저) 보장 없음**, **물리 마커(`ArUco`/`AprilTag`) 부착 불가** | 사후 폐곡선 보간과 외부 인공 표식에 의존하지 않는 로컬 중심 아키텍처 필요 |
| 프로토타입 실행 방식 | **스마트폰 로컬 저장 → `USB` 파일 추출(`adb pull`) → `PC` 오프라인 분석** | 동일 실주행 녹화본으로 반복 실험 및 정량 평가 가능 |

---

## 2. 현행 코드베이스 진단

실제 동작 시 원하는 결과가 얻어지지 않는 직접 원인과 구조적 한계는 다음과 같다.

### 2.1 `PC` 클라이언트 및 코어 `SLAM` 결함

1. **초기화·캘리브레이션 호출 누락 및 어댑터 스텁 상태**:
   - `pc_client/src/main.cpp`는 시작 시 `SLAMEngine::selectFramework()`만 호출하고 `initialize()`와 `loadCalibration()`을 호출하지 않는다(프레임워크 적용 콜백에서도 `loadCalibration()`이 전혀 호출되지 않음).
   - 4종 어댑터(`src/slam/adapters/vins_mono_adapter.cpp`, `openvins_adapter.cpp`, `orbslam3_adapter.cpp`, `basalt_adapter.cpp`)는 실제 외부 `SLAM` 라이브러리와 링크되어 있지 않고 플레이스홀더로 동작하며, `calibrated_` 미설정 가드 또는 항상 `false`를 반환하는 `getPose()`로 인해 어떤 설정에서도 유효 포즈가 생성되지 않는다.
2. **이중 `GLFW` 창 생성 및 `OpenGL 3.3 Core Profile` 규격 위반**:
   - `pc_client/src/main.cpp`가 메인 창과 `Dear ImGui` 리소스를 초기화한 직후, `pc_client/src/ui/visualization_panel.cpp` 내부의 `pc_client/src/visualizer/renderer.cpp`가 컨텍스트 공유 없이 두 번째 `GLFW` 창을 생성해 현재 스레드의 `OpenGL` 컨텍스트를 덮어쓴다.
   - `pc_client/src/visualizer/trajectory_renderer.cpp`와 `point_cloud_renderer.cpp`에는 `OpenGL 3.3 Core Profile`에서 필수인 정점 배열 객체(`VAO`, `glGenVertexArrays`)가 누락되어 모든 드로우콜이 실패한다.
   - `pc_client/src/visualizer/status_overlay.cpp`는 코어 프로파일에서 제거된 레거시 `glBegin`/`glMatrixMode` 호출과 로케일 미설정 환경에서 예외를 일으키는 `std::locale("")`을 사용한다.

### 2.2 안드로이드(`Android`) 수집·녹화·캘리브레이션 단절

1. **사용자 화면과 센서 수집 계층 미배선**:
   - `android/app/src/main/java/com/vi/slam/android/ui/MainViewModel.kt`는 `LocalRecorder` 시작·종료만 호출할 뿐, 실제 센서를 수집하는 `CameraCaptureService.kt`, `IMUCaptureService.kt`, `DataManager.kt`와 연결되어 있지 않다.
   - `CameraPreview.kt`(`CameraX`)와 `CameraCaptureService.kt`(`Camera2`)를 동시에 열면 카메라 하드웨어 경합이 발생한다.
2. **로컬 녹화 미구현·크래시·중복 기록 및 추출 불가 경로**:
   - `TimestampSynchronizer.kt`의 `SynchronizedData`에는 이미지 데이터 필드가 없고, `LocalRecorder.kt`의 비디오 프레임 인코딩(`queueInputBuffer`) 코드는 `TODO` 주석 상태로 비어 있다.
   - `LocalRecorder.kt`는 `ByteBuffer` 입력 모드로 생성한 `MediaCodec`에 대해 종료 시 `Surface` 전용 `signalEndOfInputStream()`을 호출해 실기기에서 `IllegalStateException`을 유발한다.
   - `LocalRecorder.kt`는 `30fps` 프레임마다 `60ms` 윈도우의 `IMU` 샘플을 모두 기록해 `imu_data.csv`에 동일 샘플이 약 2회씩 중복·역순 저장된다.
   - 녹화 경로가 앱 비공개 내부 저장소(`context.filesDir`)로 고정되어 비루팅 일반 스마트폰에서 `USB`로 녹화본을 꺼낼 수 없으며, `SessionRepository.kt`는 다른 경로(`sessions/*/metadata.txt`)를 조회해 히스토리가 항상 비어 있다.
3. **캘리브레이션 모의 동작 및 네이티브 라이브러리 미로드**:
   - `CalibrationViewModel.kt`는 실제 `IntrinsicCalibrator.kt`를 호출하지 않고 클릭 수 증가와 `delay(3000)`만 수행하며, 앱 전역에 `OpenCVLoader.initLocal()` 초기화가 없어 `OpenCV` 호출 시 `UnsatisfiedLinkError`가 발생한다.

### 2.3 롤링 셔터·드리프트·희소 특징점의 근본 한계

1. **카메라 설정 및 롤링 셔터 메타데이터 폐기**:
   - `CameraCaptureService.kt`는 연속 자동 초점(`CONTROL_AF_MODE_CONTINUOUS_VIDEO`)을 활성화하고 전자식 손떨림 보정(`EIS`)을 끄지 않으며, `onCaptureCompleted`에서 `TotalCaptureResult`의 `SENSOR_ROLLING_SHUTTER_SKEW`(`t_r`)와 `SENSOR_EXPOSURE_TIME`(`t_exp`)을 모두 버린다.
   - 노출 시작 시각(`t_start`)을 노출 중앙 시각(`t_mid = t_start + t_exp / 2`)으로 보정하지 않으며, `AndroidManifest.xml`에 안드로이드 12 이상 고속 관성 센서 권한(`HIGH_SAMPLING_RATE_SENSORS`)이 누락되어 있다.
2. **사후 보간 불가 인터페이스 및 희소 특징점 한계**:
   - `include/slam/i_slam_framework.hpp`는 최신 단일 포즈(`getPose()`)만 노출하고 `pc_client/src/main.cpp`는 `trajectoryHistory.push_back()`으로만 누적하는 단방향 구조여서, 루프 보정 시 과거 궤적을 소급 보간할 수 없다.
   - 기존 `SLAM` 어댑터는 프레임당 `100~300`개의 희소 특징점(`Sparse VIO`)만 다루므로, 특징점이 거의 찍히지 않는 매끈한 차체 옆면과 에폭시 바닥을 구분하는 **빈 공간 형상 인지 계층(로컬 점유 격자)** 이 전혀 존재하지 않는다.

---

## 3. 보수적 설계 원칙 및 범위 통제

과대 해석과 과잉 설계를 막기 위해 프로토타입은 아래 3가지 원칙과 제외 항목을 엄격히 준수한다.

1. **전역 지도 누적 포기 → 차량 중심 로컬 슬라이딩 격자(`20m × 20m`) 집중**:
   - 폐곡선·마커·`GNSS`가 모두 없는 지하 주차장에서 수백 미터 전역 무오차 지도를 목표로 삼지 않는다.
   - 대신 **최근 `3~10m` 이동 구간의 로컬 스케일·자세 일관성**으로 현재 가시권 내 빈 주차 공간의 물리 형상(유효 폭×깊이)을 판정한다.
2. **통신 및 다중 프레임워크 동결**:
   - 프로토타입에서 `WebRTC`, `SignalingServer`, `ZeroMQ` 실시간 전송 구현을 전면 동결한다.
   - 4개 어댑터 중 롤링 셔터(`t_r`)·온라인 시간 오프셋(`t_d`)·정차 영속도 보정(`ZUPT`)이 내장 검증된 **단일 오픈소스 시각-관성 오도메트리 1종(`OpenVINS` `ov_msckf`)** 만 순정 링크한다(외부 이미지 자이로 이중 와핑과 선제적 코어 포즈 그래프 전면 리팩토링 금지).
3. **검증되지 않은 위험 가정의 명시적 배제**:

| 배제 항목 | 배제 사유 (과대 해석 방지) | 보수적 대안 |
|---|---|---|
| `8.33ms` 단노출 강제 고정 | 지하 저조도 사각지대에서 암전(언더노출) 및 노이즈 폭증으로 특징점 추적 단절 위험 | 자동 노출(`AE`) 유지 + `ANTIBANDING_60HZ` + 최대 노출 상한만 `<= 16.6ms`로 보수적 제한 |
| 바닥 호모그래피 주차선 폭 역산 스케일 추정 | 주차 차량의 구획선 가림, 카메라 높이 순환 논리, 경차·일반·확장·장애인 규격 혼재로 인한 스케일 오염 위험 | 고정 차량 거치 높이(`H_cam`) + 층 수평 바닥 평면 + 정차 `ZUPT` 조합 우선 검증 |
| 전역 맨해튼 소실점 강제 방위각(`Yaw`) 구속 | 사선 구획·곡선 통로·차량 외곽선 에지 오인 시 정상 궤적을 강제로 꺾는 바이어스 위험 | 로컬 `VIO` 단독 베이스라인 실측 전까지 전역 직교 구속 배제 |
| 이미지 외관(`BoW`) 자동 루프 클로저 | 지하 주차장의 반복 기둥·주차선 오매칭으로 인한 맵 접힘 위험 | 프로토타입 및 지하 주차장 기본 구성에서 비활성화 |

---

## 4. 프로토타입 시스템 구조 및 세션 데이터 규격

### 4.1 전체 데이터 흐름

```mermaid
flowchart LR
    A["Android 차량 거치 로거 (Camera2 + 200Hz+ IMU)"] --> B["외부 전용 저장소 세션 패키지"]
    B --> C["USB 파일 추출 (adb pull 또는 MTP)"]
    C --> D["PC 오프라인 분석기 (Step P1: 데이터 품질 진단)"]
    D --> E["Step P2: 로컬 RS-VIO 및 차량 스케일 검증"]
    E --> F["Step P3: 4상태 로컬 2.5D 점유 격자 및 빈 공간 형상 추출"]
```

### 4.2 저장 경로 및 표준 세션 패키지

비루팅 일반 스마트폰에서 추가 저장소 권한 없이 `adb pull` 또는 파일 탐색기(`MTP`)로 바로 추출할 수 있도록 저장 경로를 `context.getExternalFilesDir("recordings")/recording_<YYYYMMDD_HHMMSS>/`로 통일한다.

```text
recording_<YYYYMMDD_HHMMSS>/
├── video.mp4            # 1280x720 @ 30fps, 15~20 Mbps H.264 (B-frame 제외)
├── frames.csv           # frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns
├── imu_data.csv         # timestamp_ns,sensor_type,x,y,z (중복 없는 단조 증가 원본)
├── calibration.yaml     # 내부 파라미터(fx,fy,cx,cy,왜곡), 외부 변환 초기값, 거치 높이 H_cam
└── metadata.json        # 기기 정보, 타임스탬프 소스, 하드웨어 지원 등급, 총 프레임/IMU 통계
```

### 4.3 파일별 상세 규격

| 파일명 | 역할 및 필수 규칙 |
|---|---|
| `video.mp4` | `MediaCodec.createInputSurface()` 기반 하드웨어 직접 인코딩으로 `CPU` 복사 부하와 `signalEndOfInputStream()` 예외를 제거한다. 압축 열화를 줄이기 위해 `15~20 Mbps` 고비트레이트 및 `B-frame` 제외 설정을 적용한다. |
| `frames.csv` | `MP4` 컨테이너에서 유실되는 프레임별 하드웨어 시각과 광학 메타데이터를 보존한다. `t_mid_ns = t_start_ns + exposure_ns / 2`로 노출 중앙 시각을 기록하며, `TotalCaptureResult`의 `SENSOR_EXPOSURE_TIME`과 `SENSOR_ROLLING_SHUTTER_SKEW`를 나노초 단위로 저장한다. |
| `imu_data.csv` | `IMUCaptureService` 콜백에서 수신된 `accel`·`gyro` 샘플을 윈도우 중복 없이 단조 증가 순서로 1회씩 기록한다. |
| `calibration.yaml` | `OpenCV` 기반 내부 캘리브레이션 결과(`fx`, `fy`, `cx`, `cy`, 왜곡 계수)와 카메라-`IMU` 외부 변환 초기값, 그리고 지면으로부터 스마트폰 카메라까지의 고정 거치 높이(`H_cam`, 미터 단위)를 포함한다. |
| `metadata.json` | 제조사·모델명, `SDK` 버전, `SENSOR_INFO_TIMESTAMP_SOURCE`(`REALTIME` 여부), `INFO_SUPPORTED_HARDWARE_LEVEL`(`LEGACY`/`LIMITED`/`FULL`/`LEVEL_3`), 총 프레임 수, 드롭 수, `IMU` 샘플 수를 기록한다. |

---

## 5. 단계별 구현 및 타당성 판정 계획

각 단계는 정량적 타당성 게이트(`Go / No-Go`)를 통과한 경우에만 다음 단계로 진행한다.

### `Step P1`. 스마트폰 정밀 로거 복구 및 `PC` 데이터 품질 진단기

- **핵심 검증 질문**: 일반 스마트폰이 저조도 지하 주차장(`5 km/h` 차량 거치)에서 시각-관성 추적과 형상 복원에 활용 가능한 원본 영상·`IMU` 품질을 확보하는가?
- **안드로이드(`Android`) 수정 항목**:
  - `CameraCaptureService.kt` + `LocalRecorder.kt`: 프리뷰 `Surface`와 `MediaCodec.createInputSurface()`를 단일 `Camera2` 세션(`1280x720 @ 30fps`)으로 통합한다. `EIS` 해제, 세션 시작 시 1회 자동 초점(`AF`) 수렴 후 초점 잠금(`LIMITED` 기기 안전 폴백 포함), `ANTIBANDING_60HZ`, 최대 노출 상한 `<= 16.6ms`를 적용한다.
  - `MainViewModel.kt`: 스트리밍 버튼은 프로토타입 단계에서 비활성화하고, 단일 캡처 서비스·`IMUCaptureService`·`LocalRecorder`를 직접 배선한다.
  - `AndroidManifest.xml`: `HIGH_SAMPLING_RATE_SENSORS` 권한을 추가한다.
  - `LocalRecorder.kt` / `SessionRepository.kt`: 저장 경로를 `getExternalFilesDir("recordings")`로 통일하고, `frames.csv` 기록 및 `imu_data.csv` 단조 무중복 직접 기록을 적용하며, `SessionRepository.kt`가 `recordings/*/metadata.json`을 읽도록 수정한다.
  - `CalibrationViewModel.kt` / `MainActivity.kt`: `OpenCVLoader.initLocal()` 초기화를 추가하고 모의 캘리브레이션을 실제 `IntrinsicCalibrator.kt` 및 `calibration.yaml` 출력과 연결한다.
- **`PC` 수정 항목**:
  - `renderer.cpp`, `visualization_panel.cpp`, `trajectory_renderer.cpp`, `point_cloud_renderer.cpp`, `status_overlay.cpp`: 이중 `GLFW` 창 제거(단일 `OpenGL` 컨텍스트 공유), `Core Profile` 필수 `VAO` 추가, `StatusOverlay`의 `Dear ImGui` 오버레이 전환.
  - `main.cpp` / `OfflineSessionLoader`(`--session <dir>`): `SLAMEngine::initialize()`·`loadCalibration()` 정상 호출 복구 및 세션 폴더 품질 진단 리포트(프레임 간격 지터, 실제 `exposure_ns`·`rolling_skew_ns` 분포, `IMU` 실효 샘플링 주파수, 지하 프레임 특징점 검출 수 분포) 출력.
- **1차 타당성 게이트 (`Go / No-Go`)**:
  - 실제 지하 주차장 `10`분 차량 서행 녹화 시 프레임 드롭 `< 1%`
  - `IMU` 유효 샘플링 `>= 200Hz` 및 타임스탬프 중복·역순 `0`건
  - 캘리브레이션 재투영 오차 `< 0.5px`
  - 지하 저조도 주행 프레임당 유효 에지/코너 특징점 `>= 100`개 안정 검출

### `Step P2`. 오프라인 로컬 롤링 셔터 `VIO` 및 차량 거치 스케일 검증

- **핵심 검증 질문**: 폐곡선·마커 없이 `100~200m`를 서행해도, 최근 `10m` 로컬 슬라이딩 구간에서 주차면 치수를 판별할 수 있는 미터 스케일과 자세가 유지되는가?
- **`PC` 분석 파이프라인 구현**:
  - **단일 백엔드 순정 링크**: `OpenVINS`(`ov_msckf`) 어댑터 1종만 실제 링크하고 `frames.csv`의 `t_mid_ns`, `rolling_skew_ns`를 전달해 내장 롤링 셔터(`t_r`) 및 온라인 시간 오프셋(`t_d`) 추정을 활성화한다(차량 엔진 진동을 감안해 `IMU` 노이즈 공분산을 보수적으로 설정).
  - **지하 영상 전처리 2종**: 전조등 이동 광원 및 저조도 대응 국소 대비 평활화(`CLAHE`)와, 유광 에폭시 바닥에 반사된 천장 조명·전조등 **고휘도 정반사 픽셀 특징점 마스킹 제외**를 적용한다.
  - **차량 물리 구속 3종**:
    1. 고정 거치 높이(`H_cam`) + 층 수평 바닥 평면 스케일 고정(경사로 진입 시 `IMU` 중력 대비 피치각 변화로 평면 구속 일시 해제)
    2. 차량 비홀로노믹 운동 구속(`NHC`, 차량 횡방향·수직 속도 `0` 소프트 구속)
    3. 정차 구간 영속도 업데이트(`ZUPT`)로 `IMU` 바이어스 드리프트 리셋
- **2차 타당성 게이트 (`Go / No-Go`)**:
  - 지하 주차장 `100~200m` 무폐곡선 주행(코너·경사로 포함) 시 트래킹 손실 `0`회
  - 영상에 관측된 실제 주차 구획 폭(`2.3~2.5m`) 및 기둥 간격 대비 최근 `10m` 로컬 구간 복원 거리의 스케일 오차 `±5%`(`±12cm` 내외) 이내

### `Step P3`. 지하 4상태 로컬 `2.5D` 점유 격자 및 빈 주차 공간 형상 복원 검증

- **핵심 검증 질문**: 로컬 3차원 복원과 바닥 분할 교차 검증만으로 돌출 콘크리트 기둥·주차 차량·카스토퍼를 구분하고, 빈 주차구역 형상을 위험 오탐 없이 추출할 수 있는가?
- **`PC` 분석 파이프라인 구현**:
  - 최근 `3~10m` 이동 키프레임 슬라이딩 윈도우와 `Step P2` 로컬 포즈를 이용해 차량 주변 `20m × 20m` 조감도 격자(`10cm` 셀)를 생성한다.
  - 무늬 없는 차체 옆면을 빈 공간으로 오인하지 않도록, **다중 프레임 모션 스테레오 3차원 높이 점군**과 **유광 에폭시 바닥·차량·기둥 시맨틱 세그멘테이션**을 교차 검증하여 각 셀을 아래 4상태로 분류한다.

| 셀 상태 | 분류 기준 | 빈 공간 판정 처리 |
|---|---|---|
| `FREE` | 바닥 세그멘테이션 확인 + 지면 대비 높이 `< 10cm` + 가림 없는 직접 관측 | 진입 가능 자유 공간 |
| `STOPPER` | 지면 대비 높이 `10~18cm` 저높이 경계(카스토퍼·바퀴 정지턱) | 장애물로 잘라내지 않고 주차면 안쪽 바퀴 정지 경계로 허용 |
| `OCCUPIED` | 높이 `>= 25cm` 고장애물 또는 차량·돌출 콘크리트 기둥 마스크 | 진입 절대 불가 영역 |
| `UNKNOWN` | 옆 주차 차량·기둥 뒤에 가려진 미관측 사각지대 | 빈 공간 판정 보류(오탐 차단) |

  - 연속 `FREE`(+ 안쪽 `STOPPER`) 영역에서 돌출 기둥을 제외한 **유효 진입 폭 `>= 2.3~2.4m` × 유효 깊이 `>= 4.8~5.0m`** 조건을 만족하는 빈 공간 폴리곤을 추출하고, 원본 영상에 재투영(오버레이)해 육안·정량 교차 검증한다.
- **최종 타당성 게이트 (`Go / No-Go`)**:
  - 실제 주차 차량·돌출 기둥·가림 사각지대를 빈 공간으로 오인하는 위험 오탐(`False Empty`) **`0`건**
  - 가시권 내 실제 빈 주차면의 유효 폭·깊이 형상 복원 성공률과, 정면 거치 시 옆 차 가림에 따른 최소 인지 가능 거리 정량 도출

---

## 6. 타당성 미달 시 폴백 의사결정 기준

각 단계에서 게이트를 통과하지 못하면 추측성 튜닝을 반복하지 않고 아래 의사결정 기준에 따라 하드웨어·센서·거치 구성을 보수적으로 전환한다.

```mermaid
flowchart TD
    P1["Step P1: 데이터 품질 게이트"] -->|통과| P2["Step P2: 로컬 RS-VIO 스케일 게이트"]
    P1 -->|실패: 저조도 블러 또는 특징점 부족| F1["노출 상한 16.6ms에서 20ms로 완화 및 전조등 ROI 집중"]
    P2 -->|통과| P3["Step P3: 4상태 점유 격자 형상 게이트"]
    P2 -->|실패: 스케일 표류 또는 회전 불안정| F2["초광각 카메라 전환 또는 ARCore 로컬 VIO 포즈 병행 비교"]
    P3 -->|통과| RT["타당성 입증: 실시간 USB 스트리밍 전환 착수"]
    P3 -->|실패: 사각지대 과다 또는 에폭시 반사 오분류| F3["거치 각도 15~25도 측면 조정, 초광각 적용, 에폭시 분할 데이터 보강"]
```

| 실패 단계 | 관측 증상 | 보수적 폴백 조치 |
|---|---|---|
| `Step P1` 미달 | 지하 저조도 구간 암전, 모션 블러 과다, 특징점 `< 100`개 | 노출 상한을 `16.6ms`에서 `20ms`로 단계적 완화하고 차량 전조등 조사 영역 중심의 관심 영역(`ROI`) 특징점 균등 추출 적용 |
| `Step P2` 미달 | 등속 직진 구간 단안 스케일 오차 `> 5%`, 조향 회전 시 트래킹 손실 | 스마트폰 초광각(`Ultra-wide`) 렌즈 전환(광시야 기둥·바닥 동시 확보) 또는 `ARCore` 로컬 `VIO` 포즈 로그를 병행 저장해 스케일 기준선 비교 |
| `Step P3` 미달 | 정면 거치 시 직각 주차면 안쪽 가림 과다, 에폭시 바닥 정반사 오분류 | 거치 각도를 전방 측면(`15°~25°`)으로 조정하거나 초광각 렌즈를 채택하고, 유광 에폭시 지하 바닥 데이터로 분할 모델 임계값 보강 |

---

## 7. 향후 실시간 시스템 전환 경로

`Step P1 ~ P3` 오프라인 타당성 게이트가 모두 통과된 이후에만 실시간 전환 작업으로 진입한다.

- **최소 침습 실시간화**: 오프라인 검증을 마친 `Step P2`(`RS-VIO`) 및 `Step P3`(로컬 `2.5D` 점유 격자) 연산 파이프라인은 그대로 유지하고, 입력 계층인 `OfflineSessionLoader`만 **`USB` 케이블(`adb forward` 기반 단일 `TCP` 루프백 스트림, `1`초 자동 재연결 포함)** 수신기로 교체한다.
- **안전 기록 병행**: 실시간 스트리밍 중 차량 진동으로 `USB` 연결이 순간 단절되더라도 안드로이드 로컬 세션 기록은 독립 유지되도록 분리한다.
