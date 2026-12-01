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

install(TARGETS vbi_mcap EXPORT vbiTargets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
)
