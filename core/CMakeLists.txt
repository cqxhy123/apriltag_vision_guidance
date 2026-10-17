cmake_minimum_required(VERSION 3.21)
project(apriltag_vision_guidance VERSION 1.1.0 LANGUAGES CXX)

# =============================================================================
# AprilTag Vision + Guidance — Core Library
# =============================================================================
# Qt-free static library (`agv_core`) built from the shared core sources.
# Depends only on OpenCV + AprilTag3 (C library).
#
# Two usage modes:
#   * Integrated: add_subdirectory(core) from the app's top-level CMakeLists.txt.
#     The app links agv_core and owns config/calibration/install handling, so
#     this file installs nothing.
#   * Standalone: configure core/CMakeLists.txt directly with
#     -DAPRILTAG3_ROOT=<path> -DOpenCV_DIR=<path> (see cmake/FindAprilTag3.cmake).
#     ROOT is the directory above core/, i.e. the repo root; it reads sources
#     from <ROOT>/src/core and headers from <ROOT>/include/core.
# =============================================================================

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Find modules ──────────────────────────────────────────────────────────
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
else()
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../cmake")
endif()

set(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

# ── Platform ──────────────────────────────────────────────────────────────
if(WIN32)
    add_compile_definitions(WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

# ── Dependencies (no Qt!) ─────────────────────────────────────────────────
find_package(OpenCV REQUIRED)
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()
find_package(AprilTag3 REQUIRED)

# ── Core library sources ──────────────────────────────────────────────────
set(CORE_SOURCES
    ${ROOT}/src/core/config.cpp
    ${ROOT}/src/core/calibration.cpp
    ${ROOT}/src/core/device_registry.cpp
    ${ROOT}/src/core/fusion.cpp
    ${ROOT}/src/core/fusion_pipeline.cpp
    ${ROOT}/src/core/tag_detector.cpp
    ${ROOT}/src/core/visualization.cpp
    ${ROOT}/src/core/csv_logger.cpp
    ${ROOT}/src/core/transmit_thread.cpp
    ${ROOT}/src/core/quaternion.cpp
    ${ROOT}/src/core/capture_thread.cpp
    ${ROOT}/src/core/serial_link.cpp
    ${ROOT}/src/core/flight_channels.cpp
    ${ROOT}/src/core/pid_guidance.cpp
)

set(CORE_HEADERS
    ${ROOT}/include/core/types.h
    ${ROOT}/include/core/config.h
    ${ROOT}/include/core/calibration.h
    ${ROOT}/include/core/device_registry.h
    ${ROOT}/include/core/fusion.h
    ${ROOT}/include/core/fusion_pipeline.h
    ${ROOT}/include/core/tag_detector.h
    ${ROOT}/include/core/visualization.h
    ${ROOT}/include/core/csv_logger.h
    ${ROOT}/include/core/transmit_thread.h
    ${ROOT}/include/core/quaternion.h
    ${ROOT}/include/core/capture_thread.h
    ${ROOT}/include/core/serial_link.h
    ${ROOT}/include/core/detection_snapshot.h
    ${ROOT}/include/core/source_time.h
    ${ROOT}/include/core/vision_output.h
    ${ROOT}/include/core/vision_protocol.h
    ${ROOT}/include/core/coordinate.h
    ${ROOT}/include/core/flight_channels.h
    ${ROOT}/include/core/pid_guidance.h
)

# ── Static library target ─────────────────────────────────────────────────
add_library(agv_core STATIC
    ${CORE_SOURCES}
    ${CORE_HEADERS}
)

# This library has no Q_OBJECT classes; do not MOC it even if the parent
# project enables CMAKE_AUTOMOC.
set_target_properties(agv_core PROPERTIES
    AUTOMOC OFF
    AUTOUIC OFF
    AUTORCC OFF
)

target_include_directories(agv_core PUBLIC ${ROOT}/include/core)

target_link_libraries(agv_core PUBLIC
    ${OpenCV_LIBS}
    apriltag3::apriltag3
)

if(WIN32)
    target_link_libraries(agv_core PUBLIC opengl32)
endif()

target_compile_options(agv_core PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

# ── Install rules — standalone builds only ─────────────────────────────────
# When add_subdirectory'd, the app project owns the install step.
if(PROJECT_IS_TOP_LEVEL)
    include(GNUInstallDirs)
    install(TARGETS agv_core
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )
    install(DIRECTORY "${ROOT}/include/core/"
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/agv_core
    )
    install(DIRECTORY "${ROOT}/config/" "${ROOT}/calibration/"
        DESTINATION ${CMAKE_INSTALL_DATADIR}/agv_core
        OPTIONAL
    )
endif()
