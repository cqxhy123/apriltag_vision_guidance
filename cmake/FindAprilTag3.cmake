#[=======================================================================[.rst:
FindAprilTag3
-------------

Find the AprilTag3 C library (https://github.com/AprilRobotics/apriltag).

Imported targets
^^^^^^^^^^^^^^^^
  ``apriltag3::apriltag3`` — static library, include directories

Result variables
^^^^^^^^^^^^^^^^
  ``APRILTAG3_FOUND``
  ``APRILTAG3_INCLUDE_DIR``
  ``APRILTAG3_LIBRARY``

Hints
^^^^^
  ``APRILTAG_ROOT``       — cmake variable or environment variable
  ``APRILTAG3_ROOT``      — cmake variable or environment variable (alternative name)

Standard search paths
^^^^^^^^^^^^^^^^^^^^^
  Windows:  C:/Libraries/apriltag, C:/apriltag
  Linux:    /usr/local, /usr, /opt/apriltag
#]=======================================================================]

if(DEFINED APRILTAG_ROOT AND NOT DEFINED APRILTAG3_ROOT)
    set(APRILTAG3_ROOT "${APRILTAG_ROOT}")
endif()
if(NOT DEFINED APRILTAG3_ROOT AND DEFINED ENV{APRILTAG3_ROOT})
    set(APRILTAG3_ROOT "$ENV{APRILTAG3_ROOT}")
endif()
if(NOT DEFINED APRILTAG3_ROOT AND DEFINED ENV{APRILTAG_ROOT})
    set(APRILTAG3_ROOT "$ENV{APRILTAG_ROOT}")
endif()

# Build hint paths list
set(_APRILTAG3_HINTS)
if(DEFINED APRILTAG3_ROOT)
    list(APPEND _APRILTAG3_HINTS "${APRILTAG3_ROOT}")
endif()

# Platform-specific default search paths
if(WIN32)
    list(APPEND _APRILTAG3_HINTS
        "C:/Libraries/apriltag"
        "C:/apriltag"
    )
else()
    list(APPEND _APRILTAG3_HINTS
        "/usr/local"
        "/usr"
        "/opt/apriltag"
    )
endif()

find_path(APRILTAG3_INCLUDE_DIR apriltag.h
    HINTS ${_APRILTAG3_HINTS}
    PATH_SUFFIXES include/apriltag include
    DOC "AprilTag3 include directory (contains apriltag.h)"
)

find_library(APRILTAG3_LIBRARY
    NAMES apriltag apriltag3
    HINTS ${_APRILTAG3_HINTS}
    PATH_SUFFIXES lib
    DOC "AprilTag3 library"
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(AprilTag3
    REQUIRED_VARS APRILTAG3_LIBRARY APRILTAG3_INCLUDE_DIR
)

if(APRILTAG3_FOUND AND NOT TARGET apriltag3::apriltag3)
    add_library(apriltag3::apriltag3 STATIC IMPORTED)
    set_target_properties(apriltag3::apriltag3 PROPERTIES
        IMPORTED_LOCATION "${APRILTAG3_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${APRILTAG3_INCLUDE_DIR}"
    )
endif()

mark_as_advanced(APRILTAG3_INCLUDE_DIR APRILTAG3_LIBRARY)
