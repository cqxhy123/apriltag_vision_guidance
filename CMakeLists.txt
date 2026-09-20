cmake_minimum_required(VERSION 3.21)
project(apriltag_vision_guidance VERSION 2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ─── Qt MOC / RCC / UIC ───
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# ─── Find modules ───
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")
include("${CMAKE_SOURCE_DIR}/cmake/WindowsDeploy.cmake")

# ─── Platform ───
if(WIN32)
    add_compile_definitions(WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

# ─── Dependencies ───
find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)
find_package(OpenCV REQUIRED)
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()
find_package(AprilTag3 REQUIRED)

# ─── Core library (Qt-free; see core/CMakeLists.txt) ─────────────────────
add_subdirectory(core)

# ─── GUI application ─────────────────────────────────────────────────────
# Only Qt-dependent code lives here. Core algorithm sources come from the
# agv_core static library above; keep this list in sync with the GUI files
# under src/gui/ and include/gui/.
set(GUI_SOURCES
    src/gui/main_qt.cpp
    src/gui/main_window.cpp
    src/gui/video_widget.cpp
    src/gui/detection_worker.cpp
    src/gui/calibration_dialog.cpp
    src/gui/calibration_wizard_widget.cpp
    src/gui/device_store.cpp
    src/gui/device_picker_dialog.cpp
    src/gui/pose_3d_widget.cpp
    src/gui/settings_dialog.cpp
    src/gui/settings_widget.cpp
    src/gui/serial_panel.cpp
    src/gui/help_guide.cpp
    src/gui/flight_view.cpp
    src/gui/monitor_page.cpp
    src/gui/platform_utils.cpp      # Qt-dependent (QCoreApplication)
)

set(GUI_HEADERS
    include/gui/main_window.h
    include/gui/video_widget.h
    include/gui/detection_worker.h
    include/gui/calibration_dialog.h
    include/gui/calibration_wizard_widget.h
    include/gui/device_store.h
    include/gui/device_picker_dialog.h
    include/gui/pose_3d_widget.h
    include/gui/settings_dialog.h
    include/gui/settings_widget.h
    include/gui/serial_panel.h
    include/gui/help_guide.h
    include/gui/theme.h
    include/gui/qt_meta_types.h
    include/gui/platform_utils.h
    include/gui/flight_view.h
    include/gui/monitor_page.h
    include/gui/settings_widget.h
    include/gui/calibration_wizard_widget.h
)

set(GUI_RESOURCES
    assets/apriltag_gui.qrc
)

qt_add_executable(apriltag_vision_guidance WIN32
    ${GUI_SOURCES}
    ${GUI_HEADERS}
    ${GUI_RESOURCES}
)

target_include_directories(apriltag_vision_guidance PRIVATE include/gui)

target_compile_definitions(apriltag_vision_guidance PRIVATE APP_VERSION="${PROJECT_VERSION}")

# OpenCV + AprilTag3 come transitively via agv_core.
target_link_libraries(apriltag_vision_guidance PRIVATE
    Qt6::Widgets
    Qt6::OpenGLWidgets
    agv_core
)

if(WIN32)
    target_link_libraries(apriltag_vision_guidance PRIVATE dwmapi opengl32)
endif()

target_compile_options(apriltag_vision_guidance PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

# ─── Post-build: deploy Qt DLLs + copy runtime config ──────────────────
# 只拷 config：仓库里的 config/ 是随代码演进的资源。calibration/ 是**本机运行期
# 数据**（标定内参与设备登记表都跟这台机器的摄像头绑定），由 device_store::calDir()
# 按需 create_directories 自建 —— 绝不从源目录往运行目录拷。否则源目录那份旧快照
# 会在每次构建时无条件覆盖运行目录（把已删除的标定文件"复活"、还可能盖掉刚标定
# 的结果）。安装规则同样排除这些机器相关文件，见下方 install 段。
deploy_qt_runtime(apriltag_vision_guidance)
copy_runtime_data(apriltag_vision_guidance config)

# ─── Tests ──────────────────────────────────────────────────────────────
include(CTest)            # defines BUILD_TESTING (default ON); off with -DBUILD_TESTING=OFF
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

# ─── Install rules (used by package.bat) ──────────────────────────────
include(GNUInstallDirs)

# Install exe → staging/
install(TARGETS apriltag_vision_guidance RUNTIME DESTINATION .)

# Deploy Qt / OpenCV / VC++ runtime DLLs at install time.
install_windows_runtime(apriltag_vision_guidance)

# Copy config and calibration. Per-machine artifacts are excluded on purpose:
# intrinsics (*.yml) and the device registry (devices.txt) belong to the
# calibrating machine's camera, so a shipped copy would silently mismatch the
# recipient's hardware. They record their own camera in the calibration wizard.
install(DIRECTORY config/         DESTINATION config)
install(DIRECTORY calibration/    DESTINATION calibration
    PATTERN "*.yml" EXCLUDE
    PATTERN "devices.txt" EXCLUDE
    PATTERN "images" EXCLUDE)

# Create empty runtime directories
install(CODE [[
    file(MAKE_DIRECTORY "${CMAKE_INSTALL_PREFIX}/videos")
    file(MAKE_DIRECTORY "${CMAKE_INSTALL_PREFIX}/output/csv")
    file(MAKE_DIRECTORY "${CMAKE_INSTALL_PREFIX}/output/plot")
]])
