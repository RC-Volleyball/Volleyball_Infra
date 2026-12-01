if(VBI_BUNDLE_ICEORYX2)
    if(NOT EXISTS "${VBI_ICEORYX2_PREFIX}/include" OR NOT EXISTS "${VBI_ICEORYX2_PREFIX}/lib")
        message(FATAL_ERROR
            "VBI_BUNDLE_ICEORYX2=ON requires include/ and lib/ under VBI_ICEORYX2_PREFIX=${VBI_ICEORYX2_PREFIX}")
    endif()
    install(DIRECTORY "${VBI_ICEORYX2_PREFIX}/include/"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    install(DIRECTORY "${VBI_ICEORYX2_PREFIX}/lib/"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}")
endif()

if(VBI_PACKAGE_PERFETTO_TOOLS)
    foreach(_vbi_tool IN ITEMS traced perfetto trace_processor_shell)
        if(NOT EXISTS "${VBI_PERFETTO_TOOLS_DIR}/${_vbi_tool}")
            message(FATAL_ERROR
                "VBI_PACKAGE_PERFETTO_TOOLS=ON missing '${_vbi_tool}' in ${VBI_PERFETTO_TOOLS_DIR}")
        endif()
        install(PROGRAMS "${VBI_PERFETTO_TOOLS_DIR}/${_vbi_tool}"
            DESTINATION "${CMAKE_INSTALL_LIBEXECDIR}/vbi")
    endforeach()
    unset(_vbi_tool)
endif()

install(DIRECTORY "${CMAKE_SOURCE_DIR}/python/vbi"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/python3/dist-packages"
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE)

configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/setup.bash.in"
    "${CMAKE_BINARY_DIR}/setup.bash"
    @ONLY)
install(FILES "${CMAKE_BINARY_DIR}/setup.bash"
    DESTINATION ".")

set(CPACK_GENERATOR "DEB;TGZ")
set(CPACK_PACKAGE_NAME "vbi-sdk")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
set(CPACK_PACKAGE_CONTACT "Volleyball Infra Maintainers <infra@volleyball.local>")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "Native iceoryx2 robotics observability, MCAP, Perfetto, ROS 2 bridge, and safety control SDK")
set(CPACK_PACKAGING_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")
set(CPACK_DEBIAN_PACKAGE_NAME "vbi-sdk")
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
set(CPACK_DEBIAN_PACKAGE_SECTION "devel")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS OFF)
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libc6, libstdc++6, libzstd1, libzstd-dev, python3 (>= 3.10)")
if(VBI_ENABLE_ROS2)
    set(CPACK_DEBIAN_PACKAGE_RECOMMENDS "ros-humble-rclcpp")
endif()

include(CPack)
