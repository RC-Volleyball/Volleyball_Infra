cmake_minimum_required(VERSION 3.22)
project(vbi VERSION 2.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(VBI_ENABLE_TRACING "Enable Perfetto tracing instrumentation" OFF)
option(VBI_ENABLE_ROS2 "Enable ROS 2 bridge tools and tests" OFF)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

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
