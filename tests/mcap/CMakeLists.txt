add_executable(vbi_mcap_unit_test mcap_unit_test.cpp)
target_link_libraries(vbi_mcap_unit_test PRIVATE vbi::mcap GTest::gtest_main)
vbi_project_options(vbi_mcap_unit_test)
add_test(NAME vbi_mcap_unit_test COMMAND vbi_mcap_unit_test)

add_executable(vbi_bag_e2e_test vbi_bag_e2e_test.cpp)
target_link_libraries(vbi_bag_e2e_test PRIVATE
    vbi::mcap
    vbi::meta
    nlohmann_json::nlohmann_json
    GTest::gtest_main
)
target_compile_definitions(vbi_bag_e2e_test PRIVATE
    VBI_BAG_EXE_PATH="$<TARGET_FILE:vbi_bag>"
)
add_dependencies(vbi_bag_e2e_test vbi_bag)
vbi_project_options(vbi_bag_e2e_test)
add_test(NAME vbi_bag_e2e_test COMMAND vbi_bag_e2e_test)
