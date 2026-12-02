string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _vbi_proc)
if(_vbi_proc STREQUAL "x86_64" OR _vbi_proc STREQUAL "amd64")
    set(_vbi_deb_arch "amd64")
elseif(_vbi_proc STREQUAL "aarch64" OR _vbi_proc STREQUAL "arm64")
    set(_vbi_deb_arch "arm64")
else()
    find_program(_vbi_dpkg dpkg)
    if(_vbi_dpkg)
        execute_process(
            COMMAND "${_vbi_dpkg}" --print-architecture
            OUTPUT_VARIABLE _vbi_deb_arch
            OUTPUT_STRIP_TRAILING_WHITESPACE)
    else()
        set(_vbi_deb_arch "${_vbi_proc}")
    endif()
    unset(_vbi_dpkg)
endif()
unset(_vbi_proc)

set(_vbi_default_distro "linux")
if(EXISTS "/etc/os-release")
    file(STRINGS "/etc/os-release" _vbi_os_rel REGEX "^VERSION_CODENAME=")
    if(_vbi_os_rel)
        list(GET _vbi_os_rel 0 _vbi_codename_line)
        string(REGEX REPLACE "^VERSION_CODENAME=[\"]?([a-zA-Z0-9._-]+)[\"]?$" "\\1"
            _vbi_codename "${_vbi_codename_line}")
        if(NOT "${_vbi_codename}" STREQUAL "" AND NOT "${_vbi_codename}" STREQUAL "${_vbi_codename_line}")
            set(_vbi_default_distro "${_vbi_codename}")
        endif()
        unset(_vbi_codename_line)
        unset(_vbi_codename)
    endif()
    unset(_vbi_os_rel)
endif()

set(VBI_DEB_DISTRO "${_vbi_default_distro}" CACHE STRING "Target Debian/Ubuntu codename (e.g. jammy)")
unset(_vbi_default_distro)
set(VBI_DEB_REVISION "1" CACHE STRING "Debian package revision number")
set(VBI_DEB_VERSION_OVERRIDE "" CACHE STRING "Optional full Debian package version override")

if(NOT "${VBI_DEB_VERSION_OVERRIDE}" STREQUAL "")
    set(_vbi_deb_version "${VBI_DEB_VERSION_OVERRIDE}")
else()
    set(_vbi_deb_version "${PROJECT_VERSION}-${VBI_DEB_REVISION}~${VBI_DEB_DISTRO}")
endif()

set(_vbi_deps_lock_sha256 "none")
if(EXISTS "${CMAKE_SOURCE_DIR}/packaging/deps.lock")
    file(SHA256 "${CMAKE_SOURCE_DIR}/packaging/deps.lock" _vbi_deps_lock_sha256)
endif()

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

if(VBI_ENABLE_ROS2)
    configure_file(
        "${CMAKE_SOURCE_DIR}/cmake/vbi-bridge-wrapper.in"
        "${CMAKE_BINARY_DIR}/vbi-bridge-wrapper"
        @ONLY)
    install(PROGRAMS "${CMAKE_BINARY_DIR}/vbi-bridge-wrapper"
        DESTINATION "${CMAKE_INSTALL_LIBEXECDIR}/vbi")
endif()

install(DIRECTORY "${CMAKE_SOURCE_DIR}/python/vbi"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/python3/dist-packages"
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE)

configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/setup.bash.in"
    "${CMAKE_BINARY_DIR}/setup.bash"
    @ONLY)
configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/setup.zsh.in"
    "${CMAKE_BINARY_DIR}/setup.zsh"
    @ONLY)
configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/build-receipt.json.in"
    "${CMAKE_BINARY_DIR}/build-receipt.json"
    @ONLY)

install(FILES
    "${CMAKE_SOURCE_DIR}/VERSION"
    "${CMAKE_BINARY_DIR}/setup.bash"
    "${CMAKE_BINARY_DIR}/setup.zsh"
    DESTINATION ".")
install(FILES "${CMAKE_BINARY_DIR}/build-receipt.json"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/vbi")

configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/debian/postinst.in"
    "${CMAKE_BINARY_DIR}/debian/postinst"
    @ONLY)
configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/debian/prerm.in"
    "${CMAKE_BINARY_DIR}/debian/prerm"
    @ONLY)
file(CHMOD
    "${CMAKE_BINARY_DIR}/debian/postinst"
    "${CMAKE_BINARY_DIR}/debian/prerm"
    PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)

set(CPACK_GENERATOR "DEB;TGZ")
configure_file(
    "${CMAKE_SOURCE_DIR}/cmake/CPackProjectConfig.cmake.in"
    "${CMAKE_BINARY_DIR}/CPackProjectConfig.cmake"
    @ONLY)
set(CPACK_PROJECT_CONFIG_FILE "${CMAKE_BINARY_DIR}/CPackProjectConfig.cmake")
set(CPACK_PACKAGE_NAME "vbi-sdk")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
set(CPACK_PACKAGE_FILE_NAME "vbi-sdk_${_vbi_deb_version}_${_vbi_deb_arch}")
set(CPACK_PACKAGE_CONTACT "Volleyball Infra Maintainers <infra@volleyball.local>")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "Native iceoryx2 robotics observability, MCAP, Perfetto, ROS 2 bridge, and safety control SDK")
set(CPACK_PACKAGING_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")
set(CPACK_DEBIAN_PACKAGE_NAME "vbi-sdk")
set(CPACK_DEBIAN_PACKAGE_VERSION "${_vbi_deb_version}")
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "${_vbi_deb_arch}")
set(CPACK_DEBIAN_FILE_NAME "vbi-sdk_${_vbi_deb_version}_${_vbi_deb_arch}.deb")
set(CPACK_DEBIAN_PACKAGE_SECTION "devel")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS OFF)
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libc6, libstdc++6, libzstd1, libzstd-dev, python3 (>= 3.10)")
set(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA
    "${CMAKE_BINARY_DIR}/debian/postinst;${CMAKE_BINARY_DIR}/debian/prerm")
if(VBI_ENABLE_ROS2)
    set(CPACK_DEBIAN_PACKAGE_RECOMMENDS "ros-humble-rclcpp")
endif()

include(CPack)
