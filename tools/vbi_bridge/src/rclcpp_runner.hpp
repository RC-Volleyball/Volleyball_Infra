#pragma once

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "vbi/meta.hpp"
#include "vbi/ros2_bridge.hpp"
#include "vbi/trace.hpp"

namespace vbi::bridge::runner {

struct CliOptions {
    std::string config_path;
    std::string iox2_root;
    std::string node_name;
    uint64_t poll_ms{2U};
    uint64_t duration_ms{0U};
    uint64_t max_messages{0U};
    bool quiet{false};
    bool trace{false};
    bool help{false};
};

inline void print_usage(const char* prog) {
    std::fprintf(stderr,
                 "Usage: %s --config FILE.yaml [--iox2-root DIR] [--node-name NAME] "
                 "[--poll-ms N] [--duration-ms N] [--max-messages N] [--trace] [--quiet]\n",
                 prog);
}

inline bool has_help_flag(int argc, const char* const* argv) noexcept {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "-h" || arg == "--help") {
            return true;
        }
    }
    return false;
}

inline bool parse_cli(const std::vector<std::string>& args, CliOptions& opts) {
    for (std::size_t i = 1U; i < args.size(); ++i) {
        const std::string_view arg(args[i]);
        auto next_val = [&](const char* flag) -> const char* {
            if (i + 1U >= args.size()) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                return nullptr;
            }
            return args[++i].c_str();
        };
        if (arg == "-h" || arg == "--help") {
            opts.help = true;
            return true;
        }
        if (arg == "--config" || arg == "-c") {
            const char* v = next_val("--config");
            if (v == nullptr)
                return false;
            opts.config_path = v;
        } else if (arg == "--iox2-root") {
            const char* v = next_val("--iox2-root");
            if (v == nullptr)
                return false;
            opts.iox2_root = v;
        } else if (arg == "--node-name") {
            const char* v = next_val("--node-name");
            if (v == nullptr)
                return false;
            opts.node_name = v;
        } else if (arg == "--poll-ms") {
            const char* v = next_val("--poll-ms");
            if (v == nullptr)
                return false;
            opts.poll_ms = std::strtoull(v, nullptr, 10);
        } else if (arg == "--duration-ms") {
            const char* v = next_val("--duration-ms");
            if (v == nullptr)
                return false;
            opts.duration_ms = std::strtoull(v, nullptr, 10);
        } else if (arg == "--max-messages") {
            const char* v = next_val("--max-messages");
            if (v == nullptr)
                return false;
            opts.max_messages = std::strtoull(v, nullptr, 10);
        } else if (arg == "--trace") {
            opts.trace = true;
        } else if (arg == "--quiet" || arg == "-q") {
            opts.quiet = true;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", args[i].c_str());
            return false;
        }
    }
    if (opts.config_path.empty()) {
        std::fprintf(stderr, "--config is required\n");
        return false;
    }
    return true;
}

inline rclcpp::QoS make_route_qos(const vbi::bridge::BridgeRoute& route) {
    rclcpp::QoS qos{rclcpp::KeepLast(static_cast<std::size_t>(route.qos_depth))};
    if (route.qos == vbi::bridge::RosQosProfile::SensorData) {
        qos.best_effort().durability_volatile();
    } else {
        qos.reliable();
    }
    return qos;
}

inline int run_bridge_with_rclcpp(int argc, char** argv) {
    const char* prog = (argc > 0 && argv != nullptr) ? argv[0] : "vbi-bridge";
    if (has_help_flag(argc, argv)) {
        print_usage(prog);
        return 0;
    }

    rclcpp::init(argc, argv);
    const std::vector<std::string> clean_args = rclcpp::remove_ros_arguments(argc, argv);

    CliOptions opts;
    if (!parse_cli(clean_args, opts)) {
        print_usage(prog);
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 2;
    }
    if (opts.help) {
        print_usage(prog);
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 0;
    }

    auto parsed = vbi::bridge::load_bridge_config_file(opts.config_path);
    if (!parsed) {
        std::fprintf(stderr, "Config error: %s\n", parsed.error.c_str());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 2;
    }
    vbi::bridge::BridgeConfig cfg = std::move(*parsed.config);
    if (!opts.iox2_root.empty()) {
        cfg.iox2_root = opts.iox2_root;
        for (auto& route : cfg.routes) {
            route.iox2_root = opts.iox2_root;
        }
    }
    if (!opts.node_name.empty()) {
        cfg.node_name = opts.node_name;
    }

    if (opts.trace) {
        vbi::trace::TraceOptions topts;
        topts.in_process = false;
        (void)vbi::trace::init(topts);
    }

    auto ros_node = rclcpp::Node::make_shared(cfg.node_name);

    std::vector<rclcpp::GenericPublisher::SharedPtr> ros_pubs(cfg.routes.size());
    std::vector<rclcpp::GenericSubscription::SharedPtr> ros_subs(cfg.routes.size());

    for (std::size_t i = 0U; i < cfg.routes.size(); ++i) {
        const auto& route = cfg.routes[i];
        if (route.direction == vbi::bridge::BridgeDirection::Iox2ToRos2 ||
            route.direction == vbi::bridge::BridgeDirection::Both) {
            ros_pubs[i] = ros_node->create_generic_publisher(route.ros2_topic, route.type,
                                                             make_route_qos(route));
        }
    }

    std::string bridge_err;
    auto bridge = vbi::bridge::BridgeCore::create(
        cfg,
        [&ros_pubs](std::size_t route_idx, const uint8_t* data, std::size_t size) -> bool {
            if (route_idx >= ros_pubs.size() || !ros_pubs[route_idx]) {
                return false;
            }
            rclcpp::SerializedMessage msg(size);
            msg.reserve(size);
            auto& raw = msg.get_rcl_serialized_message();
            if (raw.buffer == nullptr || raw.buffer_capacity < size) {
                return false;
            }
            std::memcpy(raw.buffer, data, size);
            raw.buffer_length = size;
            ros_pubs[route_idx]->publish(msg);
            return true;
        },
        &bridge_err);

    if (!bridge) {
        std::fprintf(stderr, "Bridge initialization failed: %s\n", bridge_err.c_str());
        if (opts.trace) {
            vbi::trace::shutdown();
        }
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.ignore_local_publications = true;
    for (std::size_t i = 0U; i < cfg.routes.size(); ++i) {
        const auto& route = cfg.routes[i];
        if (route.direction == vbi::bridge::BridgeDirection::Ros2ToIox2 ||
            route.direction == vbi::bridge::BridgeDirection::Both) {
            ros_subs[i] = ros_node->create_generic_subscription(
                route.ros2_topic, route.type, make_route_qos(route),
                [&bridge, i](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                    if (!msg) {
                        return;
                    }
                    const auto& raw = msg->get_rcl_serialized_message();
                    bridge->on_ros2_message(i, raw.buffer, raw.buffer_length);
                },
                sub_opts);
        }
    }

    if (!opts.quiet) {
        std::printf("vbi-bridge running (%zu routes, node=%s)\n", cfg.routes.size(),
                    cfg.node_name.c_str());
        std::fflush(stdout);
    }

    const uint64_t start_ns = vbi::now_boottime_ns();
    const uint64_t deadline_ns =
        (opts.duration_ms > 0U) ? (start_ns + opts.duration_ms * 1000000ULL) : 0U;

    while (rclcpp::ok()) {
        bridge->poll_iox2();
        rclcpp::spin_some(ros_node);
        if (opts.trace) {
            (void)vbi::trace::export_pending();
        }

        if (opts.max_messages > 0U) {
            const auto st = bridge->stats();
            if ((st.iox2_to_ros2_tx + st.ros2_to_iox2_tx) >= opts.max_messages) {
                break;
            }
        }
        if (deadline_ns > 0U && vbi::now_boottime_ns() >= deadline_ns) {
            break;
        }
        if (!bridge->wait_iox2(opts.poll_ms)) {
            break;
        }
    }

    const auto st = bridge->stats();
    if (!opts.quiet) {
        std::printf("{\"iox2_rx\":%llu,\"iox2_to_ros2_tx\":%llu,\"ros2_rx\":%llu,"
                    "\"ros2_to_iox2_tx\":%llu,\"dropped_invalid\":%llu,\"dropped_echo\":%llu}\n",
                    static_cast<unsigned long long>(st.iox2_rx),
                    static_cast<unsigned long long>(st.iox2_to_ros2_tx),
                    static_cast<unsigned long long>(st.ros2_rx),
                    static_cast<unsigned long long>(st.ros2_to_iox2_tx),
                    static_cast<unsigned long long>(st.dropped_invalid),
                    static_cast<unsigned long long>(st.dropped_echo));
    }

    if (opts.trace) {
        (void)vbi::trace::export_pending();
        vbi::trace::shutdown();
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}

} // namespace vbi::bridge::runner
