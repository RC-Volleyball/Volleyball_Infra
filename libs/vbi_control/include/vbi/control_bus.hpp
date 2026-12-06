#pragma once

#include <cstddef>
#include <cstdint>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include "vbi/control.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"
#include "vbi/trace.hpp"

namespace vbi::control {

inline auto ball_obs_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"pod", BallObservation3D::kSchemaName, "152b_v1"};
}

inline auto chassis_state_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"pod", ChassisState::kSchemaName, "144b_v1"};
}

inline auto control_cmd_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"pod", ControlCommand::kSchemaName, "88b_v1"};
}

inline auto system_stats_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{"pod", SystemStats::kSchemaName, "64b_v1"};
}

struct ControlBusOptions {
    std::string root_path;
    std::string topic_prefix;
    std::string node_name{"vbi_control"};
    std::string source_name{"vbi_control"};
    PubSubOptions pub_sub_opts{[] {
        PubSubOptions opts;
        opts.subscriber_max_buffer_size = 16U;
        return opts;
    }()};
};

/// Zero-copy POD publisher backed by native iceoryx2 Slice<uint8_t> + vbi::MsgHeader.
template <typename T> class PodPublisher {
  public:
    static_assert(std::is_trivially_copyable<T>::value, "T must be trivially copyable");
    static_assert(std::is_standard_layout<T>::value, "T must have standard layout");

    PodPublisher(RawPublisher<iox2::ServiceType::Ipc> pub, uint64_t source_hash,
                 std::string topic = {}) noexcept
        : pub_(std::move(pub)), source_hash_(source_hash), topic_(std::move(topic)) {}

    /// Loan uninitialized SHM sample, populate in-place via writer(T&), and send with zero extra
    /// copies.
    template <typename Fn>
    bool publish_in_place(Fn&& writer, uint64_t sensor_ts_ns = 0U, uint64_t trace_id = 0U,
                          uint64_t pub_ts_ns = 0U) {
        auto loaned = vbi::loan_pod_uninit<T>(pub_);
        if (!loaned.has_value()) {
            return false;
        }
        T* ptr = vbi::pod_ptr_mut<T>(*loaned);
        if (ptr == nullptr) {
            return false;
        }
        new (ptr) T{};
        writer(*ptr);

        const uint64_t pub_ts = (pub_ts_ns != 0U) ? pub_ts_ns : vbi::now_boottime_ns();
        auto& hdr = loaned->user_header_mut();
        hdr.seq = ++seq_;
        hdr.sensor_ts_ns = (sensor_ts_ns != 0U) ? sensor_ts_ns : pub_ts;
        hdr.pub_ts_ns = pub_ts;
        hdr.trace_id = (trace_id != 0U) ? trace_id : hdr.seq;
        hdr.source_hash = source_hash_;
        const vbi::MsgHeader hdr_copy = hdr;
        if (!iox2::send(iox2::assume_init(std::move(*loaned))).has_value()) {
            return false;
        }
        if (!topic_.empty()) {
            vbi::trace::on_publish(topic_, hdr_copy);
        }
        return true;
    }

    bool publish(const T& value, uint64_t sensor_ts_ns = 0U, uint64_t trace_id = 0U,
                 uint64_t pub_ts_ns = 0U) {
        return publish_in_place([&](T& dst) { dst = value; }, sensor_ts_ns, trace_id, pub_ts_ns);
    }

    [[nodiscard]] uint64_t sequence() const noexcept { return seq_; }

  private:
    RawPublisher<iox2::ServiceType::Ipc> pub_;
    uint64_t source_hash_{0U};
    uint64_t seq_{0U};
    std::string topic_;
};

/// Zero-copy POD subscriber backed by native iceoryx2 Slice<uint8_t> + vbi::MsgHeader.
template <typename T> class PodSubscriber {
  public:
    static_assert(std::is_trivially_copyable<T>::value, "T must be trivially copyable");
    static_assert(std::is_standard_layout<T>::value, "T must have standard layout");

    explicit PodSubscriber(RawSubscriber<iox2::ServiceType::Ipc> sub,
                           std::string topic = {}) noexcept
        : sub_(std::move(sub)), topic_(std::move(topic)) {}

    [[nodiscard]] auto receive_raw()
        -> iox2::bb::Expected<iox2::bb::Optional<RawSample<iox2::ServiceType::Ipc>>,
                              iox2::ReceiveError> {
        return sub_.receive();
    }

    /// Drain all queued valid samples directly from shared memory without copying payloads.
    template <typename Fn> std::size_t drain_zero_copy(Fn&& on_sample) {
        std::size_t count = 0U;
        for (;;) {
            auto maybe = sub_.receive();
            if (!maybe.has_value() || !maybe->has_value()) {
                break;
            }
            const auto& sample = **maybe;
            const auto& hdr = sample.user_header();
            const T* pod = vbi::as_pod<T>(sample);
            if (!vbi::valid_header(hdr) || pod == nullptr || hdr.payload_bytes < sizeof(T)) {
                continue;
            }
            if (!topic_.empty()) {
                vbi::trace::on_receive(topic_, hdr);
            }
            on_sample(hdr, *pod);
            ++count;
        }
        return count;
    }

    [[nodiscard]] std::optional<std::pair<vbi::MsgHeader, T>> receive_one() {
        auto maybe = sub_.receive();
        if (!maybe.has_value() || !maybe->has_value()) {
            return std::nullopt;
        }
        const auto& sample = **maybe;
        const auto& hdr = sample.user_header();
        const T* pod = vbi::as_pod<T>(sample);
        if (!vbi::valid_header(hdr) || pod == nullptr || hdr.payload_bytes < sizeof(T)) {
            return std::nullopt;
        }
        if (!topic_.empty()) {
            vbi::trace::on_receive(topic_, hdr);
        }
        return std::make_pair(hdr, *pod);
    }

  private:
    RawSubscriber<iox2::ServiceType::Ipc> sub_;
    std::string topic_;
};

/// Create an iceoryx2 IPC node with optional custom root_path and node_name.
auto make_control_node(std::string_view root_path = "", std::string_view node_name = "")
    -> iox2::Node<iox2::ServiceType::Ipc>;

/// Thin typed bus helper opening standard /control/* and /sys/stats native iceoryx2 topics.
class ControlBus {
  public:
    explicit ControlBus(ControlBusOptions opts = {});

    [[nodiscard]] iox2::Node<iox2::ServiceType::Ipc>& node() noexcept { return node_; }
    [[nodiscard]] const iox2::Node<iox2::ServiceType::Ipc>& node() const noexcept { return node_; }
    [[nodiscard]] std::string resolve_topic(std::string_view base_topic) const;
    [[nodiscard]] bool wait_ms(uint64_t millis) const noexcept;

    template <typename T>
    auto open_publisher(std::string_view topic, const ServiceDescriptor& desc) -> PodPublisher<T> {
        const std::string resolved = resolve_topic(topic);
        auto svc = vbi::open_or_create_pub_sub(node_, resolved, desc, opts_.pub_sub_opts).value();
        auto pub = svc.publisher_builder()
                       .initial_max_slice_len(sizeof(T))
                       .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                       .create()
                       .value();
        return PodPublisher<T>(std::move(pub), source_hash_, resolved);
    }

    template <typename T>
    auto open_subscriber(std::string_view topic, const ServiceDescriptor& desc)
        -> PodSubscriber<T> {
        const std::string resolved = resolve_topic(topic);
        auto svc = vbi::open_or_create_pub_sub(node_, resolved, desc, opts_.pub_sub_opts).value();
        auto sub = svc.subscriber_builder().create().value();
        return PodSubscriber<T>(std::move(sub), resolved);
    }

    auto open_ball_obs_pub() -> PodPublisher<BallObservation3D>;
    auto open_ball_obs_sub() -> PodSubscriber<BallObservation3D>;
    auto open_chassis_state_pub() -> PodPublisher<ChassisState>;
    auto open_chassis_state_sub() -> PodSubscriber<ChassisState>;
    auto open_cmd_pub() -> PodPublisher<ControlCommand>;
    auto open_cmd_sub() -> PodSubscriber<ControlCommand>;
    auto open_sys_stats_pub() -> PodPublisher<SystemStats>;
    auto open_sys_stats_sub() -> PodSubscriber<SystemStats>;

  private:
    ControlBusOptions opts_;
    iox2::Node<iox2::ServiceType::Ipc> node_;
    uint64_t source_hash_{0U};
};

} // namespace vbi::control
