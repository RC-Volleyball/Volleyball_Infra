option(VBI_MCAP_ENABLE_ZSTD "Enable ZSTD chunk compression in vbi_mcap" ON)

add_library(vbi_mcap STATIC
    src/mcap.cpp
)
add_library(vbi::mcap ALIAS vbi_mcap)
set_target_properties(vbi_mcap PROPERTIES
    EXPORT_NAME mcap
    POSITION_INDEPENDENT_CODE ON
)

vbi_project_options(vbi_mcap)
target_compile_features(vbi_mcap PUBLIC cxx_std_17)
target_include_directories(vbi_mcap PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)

if(VBI_MCAP_ENABLE_ZSTD)
    find_path(VBI_ZSTD_INCLUDE_DIR NAMES zstd.h)
    find_library(VBI_ZSTD_LIBRARY NAMES zstd libzstd)
    if(VBI_ZSTD_INCLUDE_DIR AND VBI_ZSTD_LIBRARY)
        target_include_directories(vbi_mcap PRIVATE "${VBI_ZSTD_INCLUDE_DIR}")
        target_link_libraries(vbi_mcap PRIVATE
            "$<BUILD_INTERFACE:${VBI_ZSTD_LIBRARY}>"
            "$<INSTALL_INTERFACE:zstd>")
        target_compile_definitions(vbi_mcap PRIVATE VBI_MCAP_HAVE_ZSTD=1)
    else()
        message(WARNING "VBI_MCAP_ENABLE_ZSTD=ON but libzstd not found; building without ZSTD compression")
        target_compile_definitions(vbi_mcap PRIVATE VBI_MCAP_HAVE_ZSTD=0)
    endif()
else()
    target_compile_definitions(vbi_mcap PRIVATE VBI_MCAP_HAVE_ZSTD=0)
endif()

install(TARGETS vbi_mcap EXPORT vbiTargets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
)
