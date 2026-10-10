# Minimal CTest suite for the Qt-free core algorithms: vision protocol
# packing, config-file parsing, and multi-tag fusion + EWMA temporal filter.
#
# add_subdirectory'd from the top-level CMakeLists.txt (after include(CTest)).
# Links the agv_core static library, so there is a single source of truth for
# core sources — nothing is recompiled here.
#
# Run with:  ctest --test-dir build_qt -C Release

add_executable(agv_core_tests
    test_framework.h
    test_main.cpp
    test_vision_protocol.cpp
    test_command_freshness.cpp
    test_config.cpp
    test_calibration.cpp
    test_device_registry.cpp
    test_fusion.cpp
    test_joint_pnp.cpp
    test_flight_channels.cpp
    test_pid_guidance.cpp
    test_coordinate.cpp
    test_csv_format.cpp
)

# Plain-Qt-free console test; no MOC even though the parent enables AUTOMOC.
set_target_properties(agv_core_tests PROPERTIES
    AUTOMOC OFF
    AUTOUIC OFF
    AUTORCC OFF
)

target_include_directories(agv_core_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(agv_core_tests PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

# agv_core PUBLIC-propagates include/core and OpenCV.
target_link_libraries(agv_core_tests PRIVATE agv_core)

add_test(NAME agv_core_tests COMMAND agv_core_tests)

if(WIN32)
    add_executable(agv_serial_tests test_serial_transport.cpp)
    set_target_properties(agv_serial_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    target_compile_definitions(agv_serial_tests PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
    target_compile_options(agv_serial_tests PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
    target_link_libraries(agv_serial_tests PRIVATE agv_core)
    add_test(NAME agv_serial_tests COMMAND agv_serial_tests)
endif()

# The test exe loads OpenCV dynamically; make sure opencv_world*.dll is on
# PATH for the ctest run regardless of how ctest was launched.
if(WIN32)
    _agv_opencv_dll_dir(_ocv_bin)
    if(_ocv_bin)
        file(TO_NATIVE_PATH "${_ocv_bin}" _ocv_bin_native)
        set_tests_properties(agv_core_tests PROPERTIES
            ENVIRONMENT "PATH=${_ocv_bin_native}")
        set_tests_properties(agv_serial_tests PROPERTIES
            ENVIRONMENT "PATH=${_ocv_bin_native}")
    endif()
endif()
