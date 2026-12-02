add_library(vbi_meta_core INTERFACE)
add_library(vbi::meta_core ALIAS vbi_meta_core)
set_target_properties(vbi_meta_core PROPERTIES EXPORT_NAME meta_core)

target_compile_features(vbi_meta_core INTERFACE cxx_std_17)
target_include_directories(vbi_meta_core INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/generated/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(vbi_meta_core INTERFACE Threads::Threads)

add_library(vbi_meta INTERFACE)
add_library(vbi::meta ALIAS vbi_meta)
set_target_properties(vbi_meta PROPERTIES EXPORT_NAME meta)

target_compile_features(vbi_meta INTERFACE cxx_std_17)
target_include_directories(vbi_meta INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(vbi_meta INTERFACE
    vbi::meta_core
    iceoryx2-cxx::static-lib-cxx)

install(TARGETS vbi_meta_core vbi_meta EXPORT vbiTargets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
