#include "vbi/control_bus.hpp"

#include <unistd.h>

#include <filesystem>
#include <string>
#include <utility>

namespace vbi::control {
namespace {

std::string normalize_prefix(std::string prefix) {
    while (!prefix.empty() && prefix.back() == '/') {
        prefix.pop_back();
    }
    if (!prefix.empty() && prefix.front() != '/') {
        prefix.insert(prefix.begin(), '/');
    }
    return prefix;
}

} // namespace

auto make_control_node(std::string_view root_path, std::string_view node_name)
    -> iox2::Node<iox2::ServiceType::Ipc> {
    iox2::NodeBuilder builder;
    if (!node_name.empty()) {
        const std::string name_str(node_name);
        auto maybe_name = iox2::NodeName::create(name_str.c_str());
        if (maybe_name.has_value()) {
            builder = std::move(builder).name(*maybe_name);
        }
    }

    if (!root_path.empty()) {
        const std::string root_str(root_path);
        std::error_code ec;
        std::filesystem::create_directories(root_str, ec);
        auto cfg = iox2::Config::global_config().to_owned();
        auto path = iox2::bb::Path::create(root_str.c_str()).value();
        cfg.global().set_root_path(path);
        return std::move(builder).config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();
    }

    if (::access("/tmp", W_OK | X_OK) != 0) {
        const auto fallback = std::filesystem::temp_directory_path() / "vbi_iceoryx2";
        std::error_code ec;
        std::filesystem::create_directories(fallback, ec);
        auto cfg = iox2::Config::global_config().to_owned();
        auto path = iox2::bb::Path::create(fallback.c_str()).value();
        cfg.global().set_root_path(path);
        return std::move(builder).config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();
    }

    return std::move(builder).create<iox2::ServiceType::Ipc>().value();
}

ControlBus::ControlBus(ControlBusOptions opts)
    : opts_(std::move(opts)), node_(make_control_node(opts_.root_path, opts_.node_name)),
      source_hash_(vbi::fnv1a_64(opts_.source_name)) {
    opts_.topic_prefix = normalize_prefix(std::move(opts_.topic_prefix));
}

std::string ControlBus::resolve_topic(std::string_view base_topic) const {
    if (opts_.topic_prefix.empty()) {
        return std::string(base_topic);
    }
    if (!base_topic.empty() && base_topic.front() == '/') {
        return opts_.topic_prefix + std::string(base_topic);
    }
    return opts_.topic_prefix + "/" + std::string(base_topic);
}

bool ControlBus::wait_ms(uint64_t millis) const noexcept {
    return node_.wait(iox2::bb::Duration::from_millis(millis)).has_value();
}

auto ControlBus::open_ball_obs_pub() -> PodPublisher<BallObservation3D> {
    return open_publisher<BallObservation3D>(kTopicBallObs, ball_obs_descriptor());
}

auto ControlBus::open_ball_obs_sub() -> PodSubscriber<BallObservation3D> {
    return open_subscriber<BallObservation3D>(kTopicBallObs, ball_obs_descriptor());
}

auto ControlBus::open_chassis_state_pub() -> PodPublisher<ChassisState> {
    return open_publisher<ChassisState>(kTopicChassisState, chassis_state_descriptor());
}

auto ControlBus::open_chassis_state_sub() -> PodSubscriber<ChassisState> {
    return open_subscriber<ChassisState>(kTopicChassisState, chassis_state_descriptor());
}

auto ControlBus::open_cmd_pub() -> PodPublisher<ControlCommand> {
    return open_publisher<ControlCommand>(kTopicControlCmd, control_cmd_descriptor());
}

auto ControlBus::open_cmd_sub() -> PodSubscriber<ControlCommand> {
    return open_subscriber<ControlCommand>(kTopicControlCmd, control_cmd_descriptor());
}

auto ControlBus::open_sys_stats_pub() -> PodPublisher<SystemStats> {
    return open_publisher<SystemStats>(kTopicSystemStats, system_stats_descriptor());
}

auto ControlBus::open_sys_stats_sub() -> PodSubscriber<SystemStats> {
    return open_subscriber<SystemStats>(kTopicSystemStats, system_stats_descriptor());
}

} // namespace vbi::control
