add_library(vbi_control STATIC
    src/safety_gate.cpp
    src/control_bus.cpp)
add_library(vbi::control ALIAS vbi_control)
set_target_properties(vbi_control PROPERTIES EXPORT_NAME control)

vbi_project_options(vbi_control)
target_include_directories(vbi_control PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(vbi_control PUBLIC vbi::meta)

install(TARGETS vbi_control EXPORT vbiTargets
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
