add_library(vbi_control STATIC
    src/safety_gate.cpp
    src/control_bus.cpp)
add_library(vbi::control ALIAS vbi_control)
set_target_properties(vbi_control PROPERTIES
    EXPORT_NAME control
    POSITION_INDEPENDENT_CODE ON)

vbi_project_options(vbi_control)
target_include_directories(vbi_control PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(vbi_control PUBLIC vbi::meta vbi::trace)

add_library(vbi_control_c SHARED
    src/control_c_api.cpp)
add_library(vbi::control_c ALIAS vbi_control_c)
set_target_properties(vbi_control_c PROPERTIES
    EXPORT_NAME control_c
    OUTPUT_NAME vbi_control_c)
vbi_project_options(vbi_control_c)
target_include_directories(vbi_control_c PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(vbi_control_c PRIVATE vbi::control)

add_library(vbi_ipc_c INTERFACE)
add_library(vbi::ipc_c ALIAS vbi_ipc_c)
set_target_properties(vbi_ipc_c PROPERTIES EXPORT_NAME ipc_c)
target_link_libraries(vbi_ipc_c INTERFACE vbi::control_c)

install(TARGETS vbi_control vbi_control_c vbi_ipc_c EXPORT vbiTargets
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
