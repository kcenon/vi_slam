# Underground Parking Lot Empty-Space Geometry Perception Prototype Plan

> **Language:** **English** | [한국어](parking_prototype_plan.kr.md)

| Field | Value |
|---|---|
| Document Version | `1.0.0` |
| Date | `2026-12-28` |
| Status | Draft |
| Scope | Offline Record-Transfer-Analyze Prototype Feasibility Plan |

---

## 1. Overview and Confirmed Operating Constraints

Based on the runtime defects identified in the current `vi_slam` repository and the physical constraints of underground parking lots, this document defines a conservative **offline record-transfer-analyze prototype plan**. The prototype records camera and inertial measurement unit (`IMU`) data locally on a standard smartphone, transfers each recorded session individually to a PC, and runs offline analysis to evaluate technical feasibility (`Go / No-Go`) before investing in real-time streaming.

While the ultimate product goal is a real-time, USB-tethered empty parking-space perception system inside a vehicle, isolating network latency, reconnection handling, and live encoding during the prototype phase ensures repeatable experiments on identical field recordings.

### Confirmed Target Constraints

| Dimension | Confirmed Constraint | Engineering Implication |
|---|---|---|
| Target Output | **Empty-space geometry perception** for checking parking spaces | Must extract navigable free-space width, depth, and obstacle boundaries, not only camera trajectory |
| Environment | **Indoor underground parking lots only** | No `GNSS` signal, severe magnetic distortion from rebar and vehicles, low illumination (`30-150 lux`), `60Hz` mains `LED` flicker, moving vehicle headlight illumination, glossy epoxy floor specular reflections, protruding concrete pillars, and wheel stoppers |
| Platform and Mount | **Ordinary Android smartphone** (no `LiDAR`/`ToF` depth sensor) **mounted inside a car** | Fixed camera height above ground (`H_cam`), vehicle engine and road vibration coupled into the mount |
| Motion Profile | Slow cruising at approximately `5 km/h` (`1.39 m/s`), tens to hundreds of meters | Degenerate planar constant-velocity motion degrades monocular `VIO` scale observability |
| Path and Infrastructure | **No closed-loop guarantee** (open trajectories), **no physical markers** (`ArUco`/`AprilTag`) | Cannot rely on loop-closure drift redistribution or installed fiducials; requires local metric consistency |
| Prototype Workflow | **Record on phone -> transfer files via USB (`adb pull`) -> analyze offline on PC** | Enables deterministic replay, ablation testing, and quantitative gate verification |

---

## 2. Current Codebase Gap and Failure Analysis

The existing `vi_slam` implementation cannot produce the required outputs due to concrete runtime breaks and structural mismatches.

### 2.1 PC Client and Core SLAM Defects

1. **Missing Initialization/Calibration Calls and Stub Adapters**:
   - `pc_client/src/main.cpp` calls `SLAMEngine::selectFramework()` at startup without calling `initialize()` or `loadCalibration()` (and never invokes `loadCalibration()` anywhere in `pc_client`).
   - All four adapters (`src/slam/adapters/vins_mono_adapter.cpp`, `openvins_adapter.cpp`, `orbslam3_adapter.cpp`, `basalt_adapter.cpp`) are unlinked placeholders. Three drop every frame because `calibrated_` remains `false`, while `VINSMonoEstimator::getPose()` unconditionally returns `false`, yielding zero poses across all frameworks.
2. **Dual GLFW Window Context Hijacking and OpenGL 3.3 Core Profile Violations**:
   - After `pc_client/src/main.cpp` creates the dashboard window and initializes `Dear ImGui`, `pc_client/src/ui/visualization_panel.cpp` constructs `pc_client/src/visualizer/renderer.cpp`, which spawns a second unshared `GLFW` window and hijacks the active `OpenGL` context.
   - `pc_client/src/visualizer/trajectory_renderer.cpp` and `point_cloud_renderer.cpp` omit `VAO` creation (`glGenVertexArrays`), causing every `glDrawArrays` call to fail under `OpenGL 3.3 Core Profile`.
   - `pc_client/src/visualizer/status_overlay.cpp` uses removed legacy fixed-function calls (`glBegin`, `glMatrixMode`) and calls `std::locale("")`, which throws on unconfigured Linux locales.

### 2.2 Android Capture, Recording, and Calibration Disconnections

1. **UI Disconnected from Sensor Pipelines**:
   - `android/app/src/main/java/com/vi/slam/android/ui/MainViewModel.kt` starts and stops `LocalRecorder` without wiring `CameraCaptureService.kt`, `IMUCaptureService.kt`, or `DataManager.kt`, resulting in zero recorded frames and samples.
   - Running `CameraPreview.kt` (`CameraX`) alongside `CameraCaptureService.kt` (`Camera2`) causes hardware camera contention.
2. **Broken Video Encoding, Shutdown Crash, Duplicated IMU Logs, and Private Storage Path**:
   - `SynchronizedData` (`TimestampSynchronizer.kt`) lacks an image buffer field, and `LocalRecorder.kt` leaves `MediaCodec.queueInputBuffer()` commented out as a `TODO`.
   - On stop, `LocalRecorder.kt` calls `signalEndOfInputStream()` (valid only for `Surface` input) on a `ByteBuffer`-configured `MediaCodec`, throwing `IllegalStateException` on real devices.
   - `LocalRecorder.kt` writes a `60ms` IMU window on every `30fps` frame, duplicating and reordering IMU entries in `imu_data.csv`.
   - Recordings are written to app-private internal storage (`context.filesDir`), blocking direct USB file extraction on non-rooted phones, while `SessionRepository.kt` scans a mismatched path (`sessions/*/metadata.txt`).
3. **Mock Calibration UI and Missing OpenCV Native Load**:
   - `CalibrationViewModel.kt` simulates capture counts and `delay(3000)` without calling `IntrinsicCalibrator.kt`, and the application never invokes `OpenCVLoader.initLocal()`, causing `UnsatisfiedLinkError` on real hardware.

### 2.3 Structural Limits on Rolling Shutter, Drift, and Empty-Space Perception

1. **Uncompensated Rolling Shutter and Camera Controls**:
   - `CameraCaptureService.kt` enables continuous autofocus (`CONTROL_AF_MODE_CONTINUOUS_VIDEO`), leaves electronic image stabilization (`EIS`) active, and discards `TotalCaptureResult` inside `onCaptureCompleted`, losing per-frame `SENSOR_ROLLING_SHUTTER_SKEW` (`t_r`) and `SENSOR_EXPOSURE_TIME` (`t_exp`).
   - Frame timestamps use exposure start (`t_start`) rather than mid-exposure (`t_mid = t_start + t_exp / 2`), and `AndroidManifest.xml` omits `HIGH_SAMPLING_RATE_SENSORS` required on Android 12+ for `> 200Hz` IMU capture.
2. **Append-Only Pose Pipeline and Absence of Dense Free-Space Geometry**:
   - `include/slam/i_slam_framework.hpp` exposes only the latest single pose (`getPose()`) and `pc_client/src/main.cpp` appends poses via `trajectoryHistory.push_back()`, preventing retroactive trajectory interpolation.
   - Sparse `VIO` (`100-300` corner features per frame) cannot distinguish textureless vehicle body panels from empty glossy epoxy floor; a dedicated **local occupancy/free-space layer** is required.

---

## 3. Conservative Design Principles and Scope Guardrails

To prevent over-interpretation and speculative scope creep, the prototype enforces three strict rules:

1. **Decouple Local Free-Space Perception (`20m x 20m`) from Global Map Accumulation**:
   - Do not attempt drift-free global mapping across hundreds of meters without `GNSS`, markers, or loop closures.
   - Evaluate empty parking-space width and depth strictly within a **local sliding window (`3-10m` travel)** where local scale and pose remain tightly bounded.
2. **Freeze Networking and Multi-Framework Sprawl**:
   - Freeze `WebRTC`, `SignalingServer`, and `ZeroMQ` live streaming during prototype validation.
   - Link only **one proven open-source VIO backend (`OpenVINS` `ov_msckf`)** that natively handles rolling shutter (`t_r`), online time offset (`t_d`), and zero-velocity updates (`ZUPT`). Avoid custom external gyro image warping (double-compensation risk) and premature core pose-graph rewrites.
3. **Explicitly Excluded High-Risk Assumptions**:

| Excluded Assumption | Risk Rationale | Conservative Replacement |
|---|---|---|
| Hard-coded `8.33ms` fixed shutter | Causes severe underexposure blackout and high read noise in dim underground corners | Keep auto-exposure (`AE`) with `ANTIBANDING_60HZ` and clamp only maximum exposure (`<= 16.6ms`) |
| Homography parking-line width scale estimation | Heavily occluded by parked cars, circularly depends on camera height, and fails across mixed bay widths (`2.0m-3.3m`) | Validate fixed mount height (`H_cam`) + floor plane + stationary `ZUPT` first |
| Forced global Manhattan vanishing-point `Yaw` lock | Injects trajectory bias on angled bays, curved lanes, or dominant parked-car edges | Defer global orthogonal constraints until vanilla local `VIO` baseline is measured |
| Appearance-based (`BoW`) automatic loop closure | Repetitive underground pillars trigger false-positive loops that fold the map | Keep disabled in underground prototype configuration |

---

## 4. Prototype System Architecture and Session Bundle Specification

### 4.1 End-to-End Prototype Workflow

```mermaid
flowchart LR
    A["Android Car-Mounted Logger (Camera2 and 200Hz+ IMU)"] --> B["External App Storage Session Bundle"]
    B --> C["USB File Transfer (adb pull or MTP)"]
    C --> D["PC Offline Analyzer (Step P1: Data Quality Audit)"]
    D --> E["Step P2: Local RS-VIO and Vehicle Scale Validation"]
    E --> F["Step P3: 4-State Local 2.5D Occupancy Grid and Free-Space Extraction"]
```

### 4.2 Storage Location and Standard Session Bundle

Store each recording under `context.getExternalFilesDir("recordings")/recording_<YYYYMMDD_HHMMSS>/` so any non-rooted Android phone supports direct `adb pull` or USB `MTP` file copy without extra storage permissions.

```text
recording_<YYYYMMDD_HHMMSS>/
├── video.mp4            # 1280x720 @ 30fps, 15-20 Mbps H.264 (no B-frames)
├── frames.csv           # frame_idx,t_start_ns,t_mid_ns,exposure_ns,rolling_skew_ns
├── imu_data.csv         # timestamp_ns,sensor_type,x,y,z (monotonic, non-duplicated raw stream)
├── calibration.yaml     # Intrinsics (fx,fy,cx,cy,distortion), initial extrinsics, mount height H_cam
└── metadata.json        # Device model, timestamp source, Camera2 hardware level, frame/IMU stats
```

### 4.3 Per-File Requirements

| File | Purpose and Rules |
|---|---|
| `video.mp4` | Hardware-encoded directly via `MediaCodec.createInputSurface()` to eliminate CPU YUV copies and the `signalEndOfInputStream()` crash. Configured at `15-20 Mbps` with B-frames disabled to preserve sub-pixel edges. |
| `frames.csv` | Preserves per-frame hardware timing and optical metadata discarded by MP4 containers: `t_mid_ns = t_start_ns + exposure_ns / 2`, `SENSOR_EXPOSURE_TIME`, and `SENSOR_ROLLING_SHUTTER_SKEW` in nanoseconds. |
| `imu_data.csv` | Writes raw `accel` and `gyro` samples directly from `IMUCaptureService` once per sample in monotonic timestamp order without window duplication. |
| `calibration.yaml` | Stores `OpenCV` intrinsic calibration (`fx`, `fy`, `cx`, `cy`, distortion), initial camera-to-`IMU` extrinsics, and measured camera height above ground (`H_cam` in meters). |
| `metadata.json` | Records manufacturer/model, Android `SDK`, `SENSOR_INFO_TIMESTAMP_SOURCE` (`REALTIME` status), `INFO_SUPPORTED_HARDWARE_LEVEL` (`LEGACY`/`LIMITED`/`FULL`/`LEVEL_3`), frame count, drop count, and IMU count. |

---

## 5. Three-Step Prototype Implementation and Feasibility Plan

Each step must pass its quantitative `Go / No-Go` gate before moving to the next step.

### Step P1. Smartphone Precision Logger Recovery and PC Data Quality Inspector

- **Feasibility Question**: Can an ordinary smartphone mounted in a car cruising at `5 km/h` capture usable raw video and `IMU` quality inside a dim underground parking lot?
- **Android Scope**:
  - `CameraCaptureService.kt` + `LocalRecorder.kt`: Unify preview and `MediaCodec.createInputSurface()` into a single `Camera2` session (`1280x720 @ 30fps`). Disable `EIS`, perform one-shot `AF` lock at session start (with fallback on `LIMITED` devices), enable `ANTIBANDING_60HZ`, and cap exposure at `<= 16.6ms`.
  - `MainViewModel.kt`: Disable the streaming control during prototype testing and wire single-session capture, `IMUCaptureService`, and `LocalRecorder`.
  - `AndroidManifest.xml`: Add `HIGH_SAMPLING_RATE_SENSORS`.
  - `LocalRecorder.kt` / `SessionRepository.kt`: Move output to `getExternalFilesDir("recordings")`, emit `frames.csv`, write non-duplicated `imu_data.csv`, and align `SessionRepository.kt` to `recordings/*/metadata.json`.
  - `CalibrationViewModel.kt` / `MainActivity.kt`: Call `OpenCVLoader.initLocal()` and connect `CalibrationViewModel` to `IntrinsicCalibrator.kt` and `calibration.yaml` export.
- **PC Scope**:
  - `renderer.cpp`, `visualization_panel.cpp`, `trajectory_renderer.cpp`, `point_cloud_renderer.cpp`, `status_overlay.cpp`: Remove the duplicate `GLFW` window (single shared `OpenGL` context), add `Core Profile` `VAO` bindings, and render overlay metrics through `Dear ImGui`.
  - `main.cpp` / `OfflineSessionLoader` (`--session <dir>`): Restore `SLAMEngine::initialize()` and `loadCalibration()` calls and output a data-quality report covering frame interval jitter, actual `exposure_ns` and `rolling_skew_ns` distributions, effective `IMU` rate, clock alignment, and underground feature counts.
- **Gate P1 (`Go / No-Go`)**:
  - Frame drop rate `< 1%` across a 10-minute underground drive
  - Effective `IMU` rate `>= 200Hz` with zero duplicated or out-of-order timestamps
  - Calibration reprojection error `< 0.5px`
  - Stable detection of `>= 100` valid corner/edge features per frame in low-light sections

### Step P2. Offline Local Rolling-Shutter VIO and Vehicle Scale Validation

- **Feasibility Question**: Without loop closures or markers across `100-200m` of driving, does local `VIO` preserve metric scale and pose tightly enough over a `10m` sliding window to measure parking bay dimensions?
- **PC Analysis Pipeline**:
  - **Single Vanilla Backend**: Link `OpenVINS` (`ov_msckf`) in one adapter, feeding `t_mid_ns` and `rolling_skew_ns` from `frames.csv` with online `t_d` and rolling-shutter compensation enabled and conservative `IMU` noise parameters reflecting vehicle engine vibration.
  - **Underground Preprocessing**: Apply `CLAHE` local contrast normalization (mitigating moving headlight cones and dim corners) and mask saturated high-brightness specular reflections on glossy epoxy floors from feature extraction.
  - **Vehicle Physical Constraints**:
    1. Fixed mount height (`H_cam`) + level floor-plane scale anchor (temporarily suspended when `IMU` gravity pitch indicates a ramp)
    2. Vehicle non-holonomic constraint (`NHC`, soft zero lateral/vertical velocity)
    3. Stationary zero-velocity updates (`ZUPT`) to reset `IMU` bias drift during stops
- **Gate P2 (`Go / No-Go`)**:
  - Zero tracking losses over `100-200m` of open underground driving (including turns and ramps)
  - Local `10m` distance scale error within `+/-5%` (`~+/-12cm`) compared against measured physical bay widths (`2.3-2.5m`) and pillar spacing visible in the footage

### Step P3. Four-State Local 2.5D Occupancy Grid and Empty-Space Geometry Validation

- **Feasibility Question**: Can cross-verified local 3D geometry and floor segmentation reliably separate protruding pillars, parked vehicles, and wheel stoppers to extract empty parking spaces with zero dangerous false positives?
- **PC Analysis Pipeline**:
  - Build a vehicle-centered `20m x 20m` local bird's-eye-view (`BEV`) grid (`10cm` cells) over sliding `3-10m` keyframe windows using poses from `Step P2`.
  - Cross-verify **multi-frame motion-stereo 3D height points** against **semantic segmentation (glossy epoxy floor, vehicles, concrete pillars)** to prevent textureless car doors from being labeled free space:

| Cell State | Classification Rule | Handling in Free-Space Extraction |
|---|---|---|
| `FREE` | Confirmed floor segmentation + height `< 10cm` + direct unoccluded observation | Valid navigable free space |
| `STOPPER` | Low-height boundary `10-18cm` (wheel stopper / curb block) | Permitted as inner tire-stop boundary rather than truncating bay depth |
| `OCCUPIED` | Height `>= 25cm` obstacle or vehicle / protruding concrete pillar mask | Strictly non-navigable obstacle |
| `UNKNOWN` | Occluded blind spot behind adjacent parked vehicles or pillars | Held out from free-space certification |

  - Extract contiguous `FREE` (plus inner `STOPPER`) polygons meeting minimum navigable clearance (**effective width `>= 2.3-2.4m` excluding pillars x effective depth `>= 4.8-5.0m`**) and project results onto the source video frames for visual and quantitative inspection.
- **Gate P3 (`Go / No-Go`)**:
  - **Zero** dangerous `False Empty` detections over parked cars, protruding pillars, or occluded blind spots
  - Measured recall of truly empty bays within line of sight and quantified minimum detection distance under front-facing windshield mounting

---

## 6. Conservative Fallback Decision Matrix

If a step fails its gate, apply targeted hardware or sensing adjustments rather than speculative algorithm tuning.

```mermaid
flowchart TD
    P1["Step P1: Data Quality Gate"] -->|Pass| P2["Step P2: Local RS-VIO Scale Gate"]
    P1 -->|Fail: Low-light blur or sparse features| F1["Relax exposure cap from 16.6ms to 20ms and focus ROI on headlight zone"]
    P2 -->|Pass| P3["Step P3: 4-State Occupancy Grid Gate"]
    P2 -->|Fail: Scale drift or rotation loss| F2["Switch to ultra-wide lens or log ARCore local VIO pose for comparison"]
    P3 -->|Pass| RT["Feasibility Confirmed: Proceed to Real-Time USB Pipeline"]
    P3 -->|Fail: Bay occlusion or epoxy mislabeling| F3["Angle mount 15-25 deg sideways, adopt ultra-wide lens, add epoxy segmentation data"]
```

| Failed Gate | Observed Symptom | Conservative Fallback Action |
|---|---|---|
| `Step P1` | Underexposure blackout, excessive motion blur, `< 100` features/frame | Relax exposure cap incrementally (`16.6ms -> 20ms`) and enforce uniform feature extraction within the headlight-illuminated `ROI` |
| `Step P2` | Monocular scale drift `> 5%` on straight lanes or loss during turns | Switch to the smartphone ultra-wide camera (more simultaneous pillars/floor) or log `ARCore` local `VIO` poses alongside raw sensors for scale benchmarking |
| `Step P3` | Deep occlusion inside perpendicular bays or glossy floor misclassification | Angle the car mount `15-25 deg` toward the bays or use the ultra-wide lens, and expand glossy epoxy floor training/threshold tuning |

---

## 7. Post-Prototype Path to Real-Time USB Operation

Real-time transport work begins only after `Step P1`, `Step P2`, and `Step P3` pass their offline gates:

- **Drop-In Input Replacement**: Keep the validated `Step P2` (`RS-VIO`) and `Step P3` (`2.5D` occupancy grid) stages unchanged, replacing only `OfflineSessionLoader` with a **USB-tethered single `TCP` loopback receiver (`adb forward`, 1-second auto-reconnect)**.
- **Fail-Safe Local Logging**: Keep local session recording decoupled from the USB socket so brief connector disconnects from vehicle vibration never interrupt diagnostic logging.
