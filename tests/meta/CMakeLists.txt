add_executable(vbi_meta_unit_test meta_unit_test.cpp)
target_link_libraries(vbi_meta_unit_test PRIVATE vbi::meta GTest::gtest_main)
vbi_project_options(vbi_meta_unit_test)
add_test(NAME vbi_meta_unit_test COMMAND vbi_meta_unit_test)

add_executable(vbi_meta_ipc_peer ipc_peer.cpp)
target_link_libraries(vbi_meta_ipc_peer PRIVATE vbi::meta)
vbi_project_options(vbi_meta_ipc_peer)

add_executable(vbi_meta_ipc_test ipc_two_process_test.cpp)
target_link_libraries(vbi_meta_ipc_test PRIVATE vbi::meta GTest::gtest_main)
target_compile_definitions(vbi_meta_ipc_test PRIVATE
    VBI_IPC_PEER_PATH="$<TARGET_FILE:vbi_meta_ipc_peer>")
add_dependencies(vbi_meta_ipc_test vbi_meta_ipc_peer)
vbi_project_options(vbi_meta_ipc_test)
add_test(NAME vbi_meta_ipc_test COMMAND vbi_meta_ipc_test)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(
    NAME vbi_meta_py_test
    COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}" -p "test_*.py" -v)
