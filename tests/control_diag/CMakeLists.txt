add_executable(vbi_control_test control_test.cpp)
target_link_libraries(vbi_control_test PRIVATE vbi::control GTest::gtest)
target_compile_definitions(vbi_control_test PRIVATE
    VBI_CONTROL_TEST_PATH="$<TARGET_FILE:vbi_control_test>")
vbi_project_options(vbi_control_test)
add_test(NAME vbi_control_test COMMAND vbi_control_test)

add_executable(vbi_diag_test diag_test.cpp)
target_link_libraries(vbi_diag_test PRIVATE
    vbi::control
    nlohmann_json::nlohmann_json
    GTest::gtest_main)
target_compile_definitions(vbi_diag_test PRIVATE
    VBI_SYS_BIN_PATH="$<TARGET_FILE:vbi_sys>"
    VBI_DIAG_BIN_PATH="$<TARGET_FILE:vbi_diag>"
    VBI_SIM_PLANT_BIN_PATH="$<TARGET_FILE:vbi_rl_sim_plant>"
    VBI_RL_CONTROLLER_BIN_PATH="$<TARGET_FILE:vbi_rl_controller>")
add_dependencies(vbi_diag_test vbi_sys vbi_diag vbi_rl_sim_plant vbi_rl_controller)
vbi_project_options(vbi_diag_test)
add_test(NAME vbi_diag_test COMMAND vbi_diag_test)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(
    NAME vbi_control_py_test
    COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}" -p "test_*.py" -v)
set_tests_properties(vbi_control_py_test PROPERTIES
    ENVIRONMENT "VBI_CONTROL_C_LIB=$<TARGET_FILE:vbi_control_c>")
