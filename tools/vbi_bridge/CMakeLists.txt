add_library(vbi_bridge_core STATIC
    src/bridge_core.cpp)
vbi_project_options(vbi_bridge_core)
target_compile_features(vbi_bridge_core PUBLIC cxx_std_17)
target_include_directories(vbi_bridge_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(vbi_bridge_core PUBLIC
    vbi::meta
    vbi::cdr
    vbi::trace)

add_library(vbi_fake_rclcpp INTERFACE)
target_include_directories(vbi_fake_rclcpp INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/fake_rclcpp")

add_executable(vbi-bridge-sim src/main_fake.cpp)
vbi_project_options(vbi-bridge-sim)
target_link_libraries(vbi-bridge-sim PRIVATE
    vbi_bridge_core
    vbi_fake_rclcpp)
install(TARGETS vbi-bridge-sim DESTINATION "${CMAKE_INSTALL_BINDIR}")

if(VBI_ENABLE_ROS2)
    find_package(rclcpp REQUIRED)
    add_executable(vbi-bridge src/main_ros2.cpp)
    vbi_project_options(vbi-bridge)
    target_link_libraries(vbi-bridge PRIVATE
        vbi_bridge_core
        rclcpp::rclcpp)
    install(TARGETS vbi-bridge DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()
