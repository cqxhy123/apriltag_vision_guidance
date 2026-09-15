# Windows deployment helpers (Qt DLLs, VC++ runtime, OpenCV DLLs).
# Shared by the app's post-build + install rules and by the tests' PATH setup.
# Include once from the top-level CMakeLists.txt; the functions are global.

# _agv_find_windeployqt(<out_var>)
# Resolve windeployqt from the Qt6::qmake location. Empty when unavailable.
function(_agv_find_windeployqt OUT_VAR)
    set(_wd "")
    if(TARGET Qt6::qmake)
        get_target_property(_qmake Qt6::qmake IMPORTED_LOCATION)
        get_filename_component(_qt_bin "${_qmake}" DIRECTORY)
        find_program(_windeployqt windeployqt HINTS "${_qt_bin}" NO_DEFAULT_PATH)
        if(_windeployqt AND NOT _windeployqt MATCHES "-NOTFOUND$")
            set(_wd "${_windeployqt}")
        endif()
    endif()
    set(${OUT_VAR} "${_wd}" PARENT_SCOPE)
endfunction()

# _agv_opencv_dll_dir(<out_var>)
# Directory holding opencv_world*.dll. OpenCV's imported `opencv_world`
# IMPORTED_LOCATION_* points at the DLL (bin dir) or import lib (lib dir);
# fall back to probing around OpenCV_DIR for package-root style layouts.
function(_agv_opencv_dll_dir OUT_VAR)
    set(_dir "")
    if(TARGET opencv_world)
        foreach(_prop IMPORTED_LOCATION_RELEASE IMPORTED_LOCATION_DEBUG IMPORTED_LOCATION)
            get_target_property(_loc opencv_world "${_prop}")
            if(_loc AND NOT _loc MATCHES "-NOTFOUND$")
                get_filename_component(_d "${_loc}" DIRECTORY)
                foreach(_cand "${_d}" "${_d}/../bin")
                    file(GLOB _dll "${_cand}/opencv_world*.dll")
                    if(_dll)
                        set(_dir "${_cand}")
                        break()
                    endif()
                endforeach()
                if(_dir)
                    break()
                endif()
            endif()
        endforeach()
    endif()
    if(NOT _dir AND DEFINED OpenCV_DIR)
        get_filename_component(_ocv_dir "${OpenCV_DIR}" REALPATH)
        foreach(_up "" "/.." "/../.." "/../../..")
            foreach(_suffix "" "/bin" "/x64/vc16/bin")
                file(GLOB _dll "${_ocv_dir}${_up}${_suffix}/opencv_world*.dll")
                if(_dll)
                    set(_dir "${_ocv_dir}${_up}${_suffix}")
                    break()
                endif()
            endforeach()
            if(_dir)
                break()
            endif()
        endforeach()
    endif()
    set(${OUT_VAR} "${_dir}" PARENT_SCOPE)
endfunction()

# _agv_windeployqt_args() — the flags shared by post-build and install runs.
set(_AGV_WINDEPLOYQT_ARGS --no-translations --no-system-d3d-compiler --no-opengl-sw)

# deploy_qt_runtime(<target>) — windeployqt right after building <target>.
function(deploy_qt_runtime TARGET)
    if(NOT WIN32 OR NOT TARGET Qt6::qmake)
        return()
    endif()
    _agv_find_windeployqt(_wd)
    if(NOT _wd)
        message(WARNING "windeployqt not found — Qt DLLs won't be deployed after build")
        return()
    endif()
    add_custom_command(TARGET ${TARGET} POST_BUILD
        COMMAND "${_wd}" "$<TARGET_FILE:${TARGET}>" ${_AGV_WINDEPLOYQT_ARGS}
        COMMENT "Deploying Qt DLLs..."
        VERBATIM)
endfunction()

# copy_runtime_data(<target> <dir>...) — copy runtime dirs next to the exe and
# to the top of the build tree (F5 debugging expects them relative to CWD).
function(copy_runtime_data TARGET)
    foreach(_d IN LISTS ARGN)
        add_custom_command(TARGET ${TARGET} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${CMAKE_SOURCE_DIR}/${_d}" "${CMAKE_BINARY_DIR}/${_d}"
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${CMAKE_SOURCE_DIR}/${_d}" "$<TARGET_FILE_DIR:${TARGET}>/${_d}"
            COMMENT "Copying runtime ${_d}..."
            VERBATIM)
    endforeach()
endfunction()

# install_windows_runtime(<target>) — at install time, run windeployqt on the
# installed exe and copy OpenCV + VC++ runtime DLLs next to it.
function(install_windows_runtime TARGET)
    if(NOT WIN32)
        return()
    endif()
    _agv_find_windeployqt(_wd)
    _agv_opencv_dll_dir(_ocv_bin)
    get_target_property(_exe "${TARGET}" OUTPUT_NAME)
    if(NOT _exe OR _exe STREQUAL "${TARGET}-NOTFOUND")
        set(_exe "${TARGET}")
    endif()

    install(CODE "set(__AVG_WD \"${_wd}\")")
    install(CODE "set(__AVG_OCV_BIN \"${_ocv_bin}\")")
    install(CODE "set(__AVG_EXE \"${_exe}.exe\")")
    install(CODE "set(__AVG_ARGS \"--no-translations\" \"--no-system-d3d-compiler\" \"--no-opengl-sw\")")
    install(CODE [[
        if(__AVG_WD)
            execute_process(COMMAND "${__AVG_WD}" "${CMAKE_INSTALL_PREFIX}/${__AVG_EXE}"
                ${__AVG_ARGS}
                RESULT_VARIABLE _rv)
            message(STATUS "windeployqt exit: ${_rv}")
        else()
            message(WARNING "windeployqt not found — Qt DLLs won't be deployed at install time")
        endif()
    ]])

    # VC++ runtime DLLs. windeployqt normally brings these along, but it can be
    # skipped or run from a shell without a full VS env, so copy them too.
    # Glob the CRT payload dirs directly: the CRT dir is named per toolset
    # (Microsoft.VC143.CRT / VC145.CRT / ...), and MSVC/<ver> also holds
    # version-less folders (e.g. "v145") containing only installers. Note
    # vcvars sets VCToolsRedistDir to ...\VC\Redist\MSVC\<ver>\ already, while
    # a hand-set value may stop at ...\VC\Redist\ — accept both.
    if(DEFINED ENV{VCToolsRedistDir})
        # Backslashes would be emitted verbatim into the generated install
        # script and parsed as escapes there, so normalize to forward slashes.
        file(TO_CMAKE_PATH "$ENV{VCToolsRedistDir}" _crt_root)
        file(GLOB _crt_dirs LIST_DIRECTORIES true
             "${_crt_root}/onecore/x64/Microsoft.VC*.CRT"
             "${_crt_root}/MSVC/*/onecore/x64/Microsoft.VC*.CRT")
        if(_crt_dirs)
            list(SORT _crt_dirs COMPARE NATURAL)
            list(GET _crt_dirs -1 _crt_dir)
            install(DIRECTORY "${_crt_dir}/"
                DESTINATION .
                FILES_MATCHING PATTERN "*.dll"
                PATTERN "*debug*" EXCLUDE
                PATTERN "*_d.dll" EXCLUDE)
        endif()
    else()
        message(STATUS "VCToolsRedistDir not set — skipping VC++ redist install. "
                      "Run cmake from a Visual Studio developer prompt.")
    endif()

    if(_ocv_bin)
        install(CODE [[
            # Only the release DLL, never the ~127MB *d.dll debug build.
            file(GLOB _dlls "${__AVG_OCV_BIN}/opencv_world*.dll")
            list(FILTER _dlls EXCLUDE REGEX "d\\.dll$")
            if(_dlls)
                file(INSTALL ${_dlls} DESTINATION "${CMAKE_INSTALL_PREFIX}")
                message(STATUS "Copied OpenCV DLLs from ${__AVG_OCV_BIN}")
            endif()
            file(GLOB _ffmpeg "${__AVG_OCV_BIN}/opencv_videoio_ffmpeg*.dll")
            list(FILTER _ffmpeg EXCLUDE REGEX "d\\.dll$")
            if(_ffmpeg)
                file(INSTALL ${_ffmpeg} DESTINATION "${CMAKE_INSTALL_PREFIX}")
            endif()
        ]])
    else()
        message(WARNING "OpenCV DLL dir not found — OpenCV DLLs won't be deployed at install time")
    endif()
endfunction()
