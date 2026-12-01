if(VBI_ENABLE_TRACING)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR "VBI_ENABLE_TRACING=ON currently requires Linux")
    endif()

    add_library(vbi_perfetto_sdk STATIC "${VBI_PERFETTO_SDK}/perfetto.cc")
    add_library(vbi::perfetto_sdk ALIAS vbi_perfetto_sdk)
    set_target_properties(vbi_perfetto_sdk PROPERTIES
        EXPORT_NAME perfetto_sdk
        POSITION_INDEPENDENT_CODE ON)
    target_compile_features(vbi_perfetto_sdk PUBLIC cxx_std_17)
    target_include_directories(vbi_perfetto_sdk SYSTEM PUBLIC
        "$<BUILD_INTERFACE:${VBI_PERFETTO_SDK}>")
    target_link_libraries(vbi_perfetto_sdk PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(vbi_perfetto_sdk PRIVATE -w)
    endif()

    add_library(vbi_trace STATIC src/trace.cpp)
    add_library(vbi::trace ALIAS vbi_trace)
    set_target_properties(vbi_trace PROPERTIES
        EXPORT_NAME trace
        POSITION_INDEPENDENT_CODE ON)
    target_compile_features(vbi_trace PUBLIC cxx_std_17)
    target_compile_definitions(vbi_trace PUBLIC VBI_TRACING_ENABLED=1)
    target_include_directories(vbi_trace PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
    target_link_libraries(vbi_trace
        PUBLIC vbi::meta_core
        PRIVATE vbi_perfetto_sdk)
    vbi_project_options(vbi_trace)

    install(TARGETS vbi_perfetto_sdk vbi_trace EXPORT vbiTargets)
else()
    add_library(vbi_trace INTERFACE)
    add_library(vbi::trace ALIAS vbi_trace)
    set_target_properties(vbi_trace PROPERTIES EXPORT_NAME trace)
    target_compile_features(vbi_trace INTERFACE cxx_std_17)
    target_compile_definitions(vbi_trace INTERFACE VBI_TRACING_ENABLED=0)
    target_include_directories(vbi_trace INTERFACE
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
    target_link_libraries(vbi_trace INTERFACE vbi::meta_core)

    install(TARGETS vbi_trace EXPORT vbiTargets)
endif()

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/vbi"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
