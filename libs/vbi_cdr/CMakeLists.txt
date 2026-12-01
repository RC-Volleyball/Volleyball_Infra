add_library(vbi_cdr
    src/cdr.cpp
    src/ros_messages.cpp)
add_library(vbi::cdr ALIAS vbi_cdr)
set_target_properties(vbi_cdr PROPERTIES EXPORT_NAME cdr)

vbi_project_options(vbi_cdr)
target_compile_features(vbi_cdr PUBLIC cxx_std_17)

target_include_directories(vbi_cdr PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")

install(TARGETS vbi_cdr EXPORT vbiTargets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(DIRECTORY "${CMAKE_SOURCE_DIR}/schemas/"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/vbi/schemas")
