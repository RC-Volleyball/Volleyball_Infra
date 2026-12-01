#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>

#include "iox2/log.hpp"
#include "rclcpp_runner.hpp"

int main(int argc, char** argv) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    return vbi::bridge::runner::run_bridge_with_rclcpp(argc, argv);
}
