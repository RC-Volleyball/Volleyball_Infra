add_executable(vbi_trace_unit_test trace_test.cpp)
target_link_libraries(vbi_trace_unit_test PRIVATE vbi::trace GTest::gtest_main)
vbi_project_options(vbi_trace_unit_test)
add_test(NAME vbi_trace_unit_test COMMAND vbi_trace_unit_test)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(
    NAME vbi_trace_py_test
    COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}" -p "test_*.py" -v)

if(VBI_ENABLE_TRACING)
    add_executable(vbi_trace_e2e_test trace_e2e_test.cpp)
    target_link_libraries(vbi_trace_e2e_test
        PRIVATE vbi::trace vbi::meta nlohmann_json::nlohmann_json GTest::gtest_main)
    target_compile_definitions(vbi_trace_e2e_test PRIVATE
        VBI_TRACE_CLI_PATH="${CMAKE_SOURCE_DIR}/tools/vbi_trace/vbi_trace.py"
        VBI_TRACE_TOOLS_DIR="${CMAKE_SOURCE_DIR}/build/m1-tools/bin"
        VBI_PYTHON_EXECUTABLE="${Python3_EXECUTABLE}")
    vbi_project_options(vbi_trace_e2e_test)
    add_test(NAME vbi_trace_e2e_test COMMAND vbi_trace_e2e_test)
    set_tests_properties(vbi_trace_e2e_test PROPERTIES TIMEOUT 60)
endif()
