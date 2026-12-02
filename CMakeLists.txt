cmake_minimum_required(VERSION 3.22)
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" _vbi_version_raw)
string(STRIP "${_vbi_version_raw}" _vbi_base_version)
unset(_vbi_version_raw)
project(vbi VERSION "${_vbi_base_version}" LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(VBI_ENABLE_TRACING "Enable Perfetto tracing instrumentation" OFF)
option(VBI_ENABLE_ROS2 "Enable ROS 2 bridge tools and tests" OFF)
option(VBI_BUNDLE_ICEORYX2 "Bundle prebuilt iceoryx2-cxx prefix into install tree" OFF)
set(VBI_ICEORYX2_PREFIX "${CMAKE_SOURCE_DIR}/build/provider-install"
    CACHE PATH "Path to prebuilt iceoryx2-cxx install prefix")
option(VBI_PACKAGE_PERFETTO_TOOLS "Bundle Perfetto CLI binaries into libexec/vbi" OFF)
set(VBI_PERFETTO_TOOLS_DIR "${CMAKE_SOURCE_DIR}/build/m1-tools/bin"
    CACHE PATH "Path to directory containing traced, perfetto, and trace_processor_shell")

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

find_package(Git QUIET)
set(VBI_GIT_SHA "unknown")
if(GIT_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.git")
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" rev-parse --short=12 HEAD
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        OUTPUT_VARIABLE _vbi_git_sha
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE _vbi_git_rc)
    if(_vbi_git_rc EQUAL 0 AND NOT "${_vbi_git_sha}" STREQUAL "")
        set(VBI_GIT_SHA "${_vbi_git_sha}")
    endif()
    unset(_vbi_git_sha)
    unset(_vbi_git_rc)
endif()
string(TIMESTAMP VBI_BUILD_TIME_UTC "%Y-%m-%dT%H:%M:%SZ" UTC)
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/version.hpp.in"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/include/vbi/version.hpp"
    @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/generated/include/vbi/version.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/vbi")

set(CMAKE_INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(VbiDeps)

set(_vbi_optional_subdirs
    libs/vbi_meta
    libs/vbi_cdr
    libs/vbi_mcap
    libs/vbi_trace
    libs/vbi_control
    tools/vbi_bag
    tools/vbi_trace
    tools/vbi_bridge
    tools/vbi_diag
    examples/stereo_observation
    examples/rl_control_loop
)

foreach(_vbi_dir IN LISTS _vbi_optional_subdirs)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_vbi_dir}/CMakeLists.txt")
        add_subdirectory("${_vbi_dir}")
    endif()
endforeach()
unset(_vbi_dir)
unset(_vbi_optional_subdirs)

if(BUILD_TESTING)
    set(_vbi_optional_test_subdirs
        tests/meta
        tests/mcap
        tests/trace
        tests/ros_bridge
        tests/control_diag
    )
    foreach(_vbi_dir IN LISTS _vbi_optional_test_subdirs)
        if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_vbi_dir}/CMakeLists.txt")
            add_subdirectory("${_vbi_dir}")
        endif()
    endforeach()
    unset(_vbi_dir)
    unset(_vbi_optional_test_subdirs)
endif()

set(_vbi_cmake_install_dir "${CMAKE_INSTALL_LIBDIR}/cmake/vbi")
install(EXPORT vbiTargets
    FILE vbiTargets.cmake
    NAMESPACE vbi::
    DESTINATION "${_vbi_cmake_install_dir}")

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/vbiConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/vbiConfig.cmake"
    INSTALL_DESTINATION "${_vbi_cmake_install_dir}")

write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/vbiConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMajorVersion)

install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/vbiConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/vbiConfigVersion.cmake"
    DESTINATION "${_vbi_cmake_install_dir}")
unset(_vbi_cmake_install_dir)

include(VbiPackaging)
