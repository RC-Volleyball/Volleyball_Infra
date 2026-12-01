add_executable(vbi_cdr_test cdr_test.cpp)
target_link_libraries(vbi_cdr_test PRIVATE
    vbi::cdr
    GTest::gtest_main)
target_compile_definitions(vbi_cdr_test PRIVATE
    VBI_SCHEMAS_DIR="${CMAKE_SOURCE_DIR}/schemas")
vbi_project_options(vbi_cdr_test)
add_test(NAME vbi_cdr_test COMMAND vbi_cdr_test)

add_executable(vbi_bridge_ipc_peer bridge_ipc_peer.cpp)
target_link_libraries(vbi_bridge_ipc_peer PRIVATE
    vbi::meta
    vbi::cdr)
vbi_project_options(vbi_bridge_ipc_peer)

add_executable(vbi_bridge_test bridge_test.cpp)
target_link_libraries(vbi_bridge_test PRIVATE
    vbi_bridge_core
    vbi_fake_rclcpp
    vbi::meta
    vbi::cdr
    GTest::gtest_main
    Threads::Threads)
target_compile_definitions(vbi_bridge_test PRIVATE
    VBI_BRIDGE_PEER_PATH="$<TARGET_FILE:vbi_bridge_ipc_peer>"
    VBI_BRIDGE_SIM_PATH="$<TARGET_FILE:vbi-bridge-sim>")
add_dependencies(vbi_bridge_test vbi_bridge_ipc_peer vbi-bridge-sim)
vbi_project_options(vbi_bridge_test)
add_test(NAME vbi_bridge_test COMMAND vbi_bridge_test)
