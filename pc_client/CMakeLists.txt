cmake_minimum_required(VERSION 3.16)
project(vi_slam_pc_client VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

# Find required packages
find_package(OpenCV 4.5 REQUIRED COMPONENTS core imgproc imgcodecs videoio features2d)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Ceres QUIET)
find_package(glfw3 QUIET)

if(glfw3_FOUND)
    # Fetch Dear ImGui with pinned URL and hash for reproducible builds
    include(FetchContent)
    FetchContent_Declare(
        imgui
        URL https://github.com/ocornut/imgui/archive/refs/tags/v1.90.1.tar.gz
        URL_HASH SHA256=21dcc985bb2ae8fe48047c86135dbc438d6980a8f2e08babbda5be820592f282
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(imgui)
endif()

# Check if ZMQ is available
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(ZMQ libzmq QUIET)
endif()

# Include directories
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/../include
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

if(CERES_FOUND)
    include_directories(${CERES_INCLUDE_DIRS})
endif()

if(ZMQ_FOUND)
    include_directories(${ZMQ_INCLUDE_DIRS})
endif()

# Source files
add_library(${PROJECT_NAME}_offline_session STATIC
    ${PROJECT_SOURCE_DIR}/../src/offline/offline_session_loader.cpp
    ${PROJECT_SOURCE_DIR}/../src/offline/quality_report.cpp
)
target_link_libraries(${PROJECT_NAME}_offline_session PUBLIC ${OpenCV_LIBS} Eigen3::Eigen)

set(PC_CLIENT_SOURCES
    src/main.cpp
    src/webrtc_receiver.cpp
    ${PROJECT_SOURCE_DIR}/../src/common/logging.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/slam_engine.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/adapters/vins_mono_adapter.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/adapters/openvins_adapter.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/adapters/orbslam3_adapter.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/adapters/basalt_adapter.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/output/trajectory_exporter.cpp
    ${PROJECT_SOURCE_DIR}/../src/slam/output/pointcloud_exporter.cpp
)

# Visualizer sources (optional, only if GLFW is found)
if(glfw3_FOUND)
    set(OFFSCREEN_SOURCES
        src/ui/visualization_panel.cpp
        src/visualizer/renderer.cpp
        src/visualizer/point_cloud_renderer.cpp
        src/visualizer/trajectory_renderer.cpp
        src/visualizer/camera_controller.cpp
        src/visualizer/status_overlay.cpp
    )
    set(VISUALIZER_SOURCES
        ${OFFSCREEN_SOURCES}
        src/ui/connection_panel.cpp
        src/ui/stats_panel.cpp
        src/ui/framework_panel.cpp
        src/ui/export_panel.cpp
        src/ui/config_panel.cpp
        src/ui/offline_panel.cpp
        src/config/settings.cpp
    )

    # Dear ImGui sources
    add_library(${PROJECT_NAME}_imgui_core STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_demo.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    )
    target_include_directories(${PROJECT_NAME}_imgui_core PUBLIC ${imgui_SOURCE_DIR})
    set(IMGUI_SOURCES
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
endif()

# Executable
add_executable(${PROJECT_NAME}
    ${PC_CLIENT_SOURCES}
    ${VISUALIZER_SOURCES}
    ${IMGUI_SOURCES}
)

# Link libraries
target_link_libraries(${PROJECT_NAME}
    ${PROJECT_NAME}_offline_session
)

if(CERES_FOUND)
    target_link_libraries(${PROJECT_NAME} ${CERES_LIBRARIES})
    target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_CERES)
endif()

if(ZMQ_FOUND)
    target_link_libraries(${PROJECT_NAME} ${ZMQ_LINK_LIBRARIES})
    target_include_directories(${PROJECT_NAME} PRIVATE ${ZMQ_INCLUDE_DIRS})
    target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_ZMQ)
endif()

if(glfw3_FOUND)
    target_link_libraries(${PROJECT_NAME} glfw ${PROJECT_NAME}_imgui_core)
    find_package(OpenGL REQUIRED)
    target_link_libraries(${PROJECT_NAME} ${OPENGL_LIBRARIES})
    target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_VISUALIZER)

    # Add Dear ImGui include directories
    target_include_directories(${PROJECT_NAME} PRIVATE
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )
endif()

# Keep the default adapter config available when launched from another directory.
configure_file(../config/vins_mono.yaml config/vins_mono.yaml COPYONLY)
install(FILES ../config/vins_mono.yaml DESTINATION bin/config)

# Installation
install(TARGETS ${PROJECT_NAME}
    RUNTIME DESTINATION bin
)

# Testing
option(BUILD_TESTS "Build tests" ON)
if(BUILD_TESTS)
    enable_testing()
    add_executable(${PROJECT_NAME}_test_offline_session_loader ../tests/test_offline_session_loader.cpp)
    target_link_libraries(${PROJECT_NAME}_test_offline_session_loader ${PROJECT_NAME}_offline_session)
    add_test(NAME ${PROJECT_NAME}_test_offline_session_loader COMMAND ${PROJECT_NAME}_test_offline_session_loader)

    add_test(NAME ${PROJECT_NAME}_config COMMAND ${PROJECT_NAME}
        --config ${PROJECT_SOURCE_DIR}/../config/pc_client_config.yaml --headless)
    add_test(NAME ${PROJECT_NAME}_missing_session_path COMMAND ${PROJECT_NAME} --session)
    set_tests_properties(${PROJECT_NAME}_missing_session_path PROPERTIES WILL_FAIL TRUE)

    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_executable(test_webrtc_receiver
            tests/test_webrtc_receiver.cpp
            src/webrtc_receiver.cpp
        )
        target_link_libraries(test_webrtc_receiver
            opencv_core
            Eigen3::Eigen
            GTest::GTest
            GTest::Main
        )
        add_test(NAME webrtc_receiver_test COMMAND test_webrtc_receiver)

        # Visualizer tests (only if GLFW is found)
        if(glfw3_FOUND)
            add_executable(test_renderer
                tests/visualizer/test_renderer.cpp
                src/visualizer/renderer.cpp
            )
            target_link_libraries(test_renderer
                Eigen3::Eigen
                glfw
                ${OPENGL_LIBRARIES}
                GTest::GTest
                GTest::Main
            )
            add_test(NAME renderer_test COMMAND test_renderer)

            add_executable(test_point_cloud_renderer
                tests/visualizer/test_point_cloud_renderer.cpp
                src/visualizer/renderer.cpp
                src/visualizer/point_cloud_renderer.cpp
            )
            target_link_libraries(test_point_cloud_renderer
                Eigen3::Eigen
                glfw
                ${OPENGL_LIBRARIES}
                GTest::GTest
                GTest::Main
            )
            add_test(NAME point_cloud_renderer_test COMMAND test_point_cloud_renderer)

            add_executable(test_trajectory_renderer
                tests/visualizer/test_trajectory_renderer.cpp
                src/visualizer/renderer.cpp
                src/visualizer/trajectory_renderer.cpp
            )
            target_link_libraries(test_trajectory_renderer
                Eigen3::Eigen
                glfw
                ${OPENGL_LIBRARIES}
                GTest::GTest
                GTest::Main
            )
            add_test(NAME trajectory_renderer_test COMMAND test_trajectory_renderer)

            add_executable(test_camera_controller
                tests/visualizer/test_camera_controller.cpp
                src/visualizer/camera_controller.cpp
            )
            target_link_libraries(test_camera_controller
                Eigen3::Eigen
                GTest::GTest
                GTest::Main
            )
            add_test(NAME camera_controller_test COMMAND test_camera_controller)

            add_executable(test_status_overlay
                tests/visualizer/test_status_overlay.cpp
                src/visualizer/status_overlay.cpp
            )
            target_link_libraries(test_status_overlay
                ${PROJECT_NAME}_imgui_core
                Eigen3::Eigen
                glfw
                ${OPENGL_LIBRARIES}
                GTest::GTest
                GTest::Main
            )
            add_test(NAME status_overlay_test COMMAND test_status_overlay)

            add_executable(${PROJECT_NAME}_test_visualization_panel
                tests/visualizer/test_visualization_panel.cpp
                src/ui/offline_panel.cpp
                ${OFFSCREEN_SOURCES}
            )
            target_link_libraries(${PROJECT_NAME}_test_visualization_panel
                ${PROJECT_NAME}_offline_session ${PROJECT_NAME}_imgui_core
                glfw ${OPENGL_LIBRARIES}
                GTest::GTest GTest::Main
            )
            add_test(NAME visualization_panel_test COMMAND ${PROJECT_NAME}_test_visualization_panel)

            message(STATUS "  Visualizer tests: ENABLED")
        endif()

        message(STATUS "  Tests: ENABLED (GTest found)")
    else()
        message(STATUS "  GTest suite disabled, offline session tests enabled")
    endif()
else()
    message(STATUS "  Tests: DISABLED")
endif()

# Python bindings (optional)
option(BUILD_PYTHON_BINDINGS "Build Python bindings" ON)
if(BUILD_PYTHON_BINDINGS)
    find_package(Python3 COMPONENTS Interpreter Development)
    if(Python3_FOUND)
        message(STATUS "Python3 found: ${Python3_VERSION}")
        message(STATUS "Python bindings will be built in python/ directory")
    endif()
endif()

# Print configuration
message(STATUS "")
message(STATUS "VI-SLAM PC Client Configuration:")
message(STATUS "  Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "  Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "  OpenCV version: ${OpenCV_VERSION}")
message(STATUS "  Eigen3 version: ${Eigen3_VERSION}")
if(CERES_FOUND)
    message(STATUS "  Ceres version: ${CERES_VERSION}")
else()
    message(STATUS "  Ceres: NOT FOUND (optional)")
endif()
if(ZMQ_FOUND)
    message(STATUS "  ZMQ found: YES")
else()
    message(STATUS "  ZMQ: NOT FOUND (optional)")
endif()
if(glfw3_FOUND)
    message(STATUS "  GLFW3 found: YES")
    message(STATUS "  Visualizer module: ENABLED")
else()
    message(STATUS "  GLFW3: NOT FOUND (optional)")
    message(STATUS "  Visualizer module: DISABLED")
endif()
message(STATUS "")
