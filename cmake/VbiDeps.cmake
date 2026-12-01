if(EXISTS "${CMAKE_SOURCE_DIR}/build/provider-install")
    if(NOT "${CMAKE_SOURCE_DIR}/build/provider-install" IN_LIST CMAKE_PREFIX_PATH)
        list(APPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/build/provider-install")
    endif()
endif()

find_package(Threads REQUIRED)
find_package(iceoryx2-cxx 0.10 CONFIG REQUIRED)

set(VBI_NLOHMANN_JSON_DIR "${CMAKE_SOURCE_DIR}/build/deps/nlohmann-3.12.0"
    CACHE PATH "Path to offline nlohmann_json headers")

if(NOT TARGET nlohmann_json::nlohmann_json)
    find_package(nlohmann_json 3.12 CONFIG QUIET)
endif()

if(NOT TARGET nlohmann_json::nlohmann_json)
    if(EXISTS "${VBI_NLOHMANN_JSON_DIR}/nlohmann/json.hpp")
        set(_vbi_nlohmann_include "${VBI_NLOHMANN_JSON_DIR}")
    elseif(EXISTS "${VBI_NLOHMANN_JSON_DIR}/single_include/nlohmann/json.hpp")
        set(_vbi_nlohmann_include "${VBI_NLOHMANN_JSON_DIR}/single_include")
    else()
        message(FATAL_ERROR
            "Unable to locate nlohmann/json.hpp under VBI_NLOHMANN_JSON_DIR=${VBI_NLOHMANN_JSON_DIR}")
    endif()

    add_library(nlohmann_json_vbi INTERFACE)
    add_library(nlohmann_json::nlohmann_json ALIAS nlohmann_json_vbi)
    set_target_properties(nlohmann_json_vbi PROPERTIES EXPORT_NAME nlohmann_json)
    target_include_directories(nlohmann_json_vbi SYSTEM INTERFACE
        "$<BUILD_INTERFACE:${_vbi_nlohmann_include}>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/vbi/third_party>")
    install(TARGETS nlohmann_json_vbi EXPORT vbiTargets)
    install(FILES "${_vbi_nlohmann_include}/nlohmann/json.hpp"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/vbi/third_party/nlohmann")
    unset(_vbi_nlohmann_include)
endif()

if(BUILD_TESTING)
    set(VBI_GTEST_SOURCE "${CMAKE_SOURCE_DIR}/build/deps/googletest-52eb8108"
        CACHE PATH "Path to offline GoogleTest source tree")
    if(NOT TARGET GTest::gtest)
        if(EXISTS "${VBI_GTEST_SOURCE}/CMakeLists.txt")
            set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
            set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
            set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
            add_subdirectory("${VBI_GTEST_SOURCE}" "${CMAKE_BINARY_DIR}/_deps/googletest" EXCLUDE_FROM_ALL)
        else()
            find_package(GTest CONFIG REQUIRED)
        endif()
    endif()
endif()

if(VBI_ENABLE_TRACING)
    set(VBI_PERFETTO_SDK "${CMAKE_SOURCE_DIR}/build/m1-tools/sdk"
        CACHE PATH "Path to offline Perfetto C++ SDK")
    if(NOT EXISTS "${VBI_PERFETTO_SDK}/perfetto.h" OR NOT EXISTS "${VBI_PERFETTO_SDK}/perfetto.cc")
        message(FATAL_ERROR
            "VBI_ENABLE_TRACING=ON requires perfetto.h and perfetto.cc under VBI_PERFETTO_SDK=${VBI_PERFETTO_SDK}")
    endif()
endif()

function(vbi_project_options target)
    target_compile_features(${target} PRIVATE cxx_std_17)
    set_target_properties(${target} PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror)
    elseif(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX /permissive-)
    endif()
endfunction()
