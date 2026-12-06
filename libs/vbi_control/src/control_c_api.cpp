#include "vbi/control_c_api.h"

#include <algorithm>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "vbi/control_bus.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"
#include "vbi/trace.hpp"

struct vbi_ipc_node {
    explicit vbi_ipc_node(iox2::Node<iox2::ServiceType::Ipc> n) : node(std::move(n)) {}
    iox2::Node<iox2::ServiceType::Ipc> node;
};

struct vbi_ipc_pub {
    std::string topic;
    vbi::RawService<iox2::ServiceType::Ipc> service;
    vbi::RawPublisher<iox2::ServiceType::Ipc> pub;
    uint64_t source_hash{0U};
    uint64_t seq{0U};
};

struct vbi_ipc_sub {
    std::string topic;
    vbi::RawService<iox2::ServiceType::Ipc> service;
    vbi::RawSubscriber<iox2::ServiceType::Ipc> sub;
};

namespace {

std::string safe_str(const char* s) { return (s != nullptr) ? std::string(s) : std::string{}; }

} // namespace

extern "C" {

vbi_ipc_node_t* vbi_ipc_node_create(const char* root_path, const char* node_name) {
    try {
        iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
        iox2::NodeBuilder builder;
        builder = std::move(builder).signal_handling_mode(iox2::SignalHandlingMode::Disabled);
        if (node_name != nullptr && node_name[0] != '\0') {
            auto maybe_name = iox2::NodeName::create(node_name);
            if (maybe_name.has_value()) {
                builder = std::move(builder).name(*maybe_name);
            }
        }
        auto cfg = iox2::Config::global_config().to_owned();
        if (root_path != nullptr && root_path[0] != '\0') {
            auto p = iox2::bb::Path::create(root_path);
            if (!p.has_value()) {
                return nullptr;
            }
            cfg.global().set_root_path(*p);
        }
        auto node_res = std::move(builder).config(std::move(cfg)).create<iox2::ServiceType::Ipc>();
        if (!node_res.has_value()) {
            return nullptr;
        }
        return new vbi_ipc_node(std::move(*node_res));
    } catch (...) {
        return nullptr;
    }
}

void vbi_ipc_node_destroy(vbi_ipc_node_t* node) { delete node; }

int vbi_ipc_node_wait_ms(vbi_ipc_node_t* node, uint64_t millis) {
    if (node == nullptr) {
        return 0;
    }
    return node->node.wait(iox2::bb::Duration::from_millis(millis)).has_value() ? 1 : 0;
}

vbi_ipc_pub_t* vbi_ipc_pub_open(vbi_ipc_node_t* node, const char* topic, const char* encoding,
                                const char* schema, const char* schema_hash,
                                const char* source_name, uint64_t initial_max_slice_len,
                                uint64_t subscriber_max_buffer_size) {
    if (node == nullptr || topic == nullptr || topic[0] == '\0') {
        return nullptr;
    }
    try {
        const vbi::ServiceDescriptor desc{
            safe_str(encoding).empty() ? "raw" : safe_str(encoding),
            safe_str(schema),
            safe_str(schema_hash),
        };
        vbi::PubSubOptions popts;
        popts.subscriber_max_buffer_size = std::max<uint64_t>(1U, subscriber_max_buffer_size);
        auto svc_res = vbi::open_or_create_pub_sub(node->node, topic, desc, popts);
        if (!svc_res.has_value()) {
            return nullptr;
        }
        const uint64_t init_len = std::max<uint64_t>(64U, initial_max_slice_len);
        auto pub_res = svc_res->publisher_builder()
                           .initial_max_slice_len(init_len)
                           .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                           .create();
        if (!pub_res.has_value()) {
            return nullptr;
        }
        const std::string src = safe_str(source_name);
        const uint64_t hash = src.empty() ? vbi::fnv1a_64(topic) : vbi::fnv1a_64(src);
        return new vbi_ipc_pub{std::string(topic), std::move(*svc_res), std::move(*pub_res), hash,
                               0U};
    } catch (...) {
        return nullptr;
    }
}

void vbi_ipc_pub_destroy(vbi_ipc_pub_t* pub) { delete pub; }

int vbi_ipc_pub_send_with_ts(vbi_ipc_pub_t* pub, const void* payload, size_t payload_len,
                             uint64_t sensor_ts_ns, uint64_t pub_ts_ns, uint64_t trace_id,
                             uint64_t* out_seq) {
    if (pub == nullptr || (payload_len > 0U && payload == nullptr)) {
        return 0;
    }
    try {
        auto sample_res = pub->pub.loan_slice_uninit(payload_len);
        if (!sample_res.has_value()) {
            return 0;
        }
        if (payload_len > 0U) {
            auto mut = sample_res->payload_mut();
            if (mut.data() == nullptr || mut.number_of_bytes() < payload_len) {
                return 0;
            }
            std::memcpy(mut.data(), payload, payload_len);
        }
        const uint64_t pub_ts = (pub_ts_ns != 0U) ? pub_ts_ns : vbi::now_boottime_ns();
        auto& hdr = sample_res->user_header_mut();
        hdr = vbi::MsgHeader{};
        hdr.seq = ++pub->seq;
        hdr.sensor_ts_ns = (sensor_ts_ns != 0U) ? sensor_ts_ns : pub_ts;
        hdr.pub_ts_ns = pub_ts;
        hdr.trace_id = (trace_id != 0U) ? trace_id : hdr.seq;
        hdr.source_hash = pub->source_hash;
        hdr.payload_bytes = static_cast<uint32_t>(payload_len);
        const vbi::MsgHeader hdr_copy = hdr;
        if (!iox2::send(iox2::assume_init(std::move(*sample_res))).has_value()) {
            return 0;
        }
        if (out_seq != nullptr) {
            *out_seq = hdr_copy.seq;
        }
        vbi::trace::on_publish(pub->topic, hdr_copy);
        return 1;
    } catch (...) {
        return 0;
    }
}

int vbi_ipc_pub_send(vbi_ipc_pub_t* pub, const void* payload, size_t payload_len,
                     uint64_t sensor_ts_ns, uint64_t trace_id, uint64_t* out_seq) {
    return vbi_ipc_pub_send_with_ts(pub, payload, payload_len, sensor_ts_ns, 0U, trace_id, out_seq);
}

vbi_ipc_sub_t* vbi_ipc_sub_open(vbi_ipc_node_t* node, const char* topic, const char* encoding,
                                const char* schema, const char* schema_hash,
                                uint64_t subscriber_max_buffer_size) {
    if (node == nullptr || topic == nullptr || topic[0] == '\0') {
        return nullptr;
    }
    try {
        const vbi::ServiceDescriptor desc{
            safe_str(encoding),
            safe_str(schema),
            safe_str(schema_hash),
        };
        vbi::PubSubOptions popts;
        popts.subscriber_max_buffer_size = std::max<uint64_t>(1U, subscriber_max_buffer_size);
        auto svc_res = vbi::open_or_create_pub_sub(node->node, topic, desc, popts);
        if (!svc_res.has_value()) {
            return nullptr;
        }
        auto sub_res = svc_res->subscriber_builder().create();
        if (!sub_res.has_value()) {
            return nullptr;
        }
        return new vbi_ipc_sub{std::string(topic), std::move(*svc_res), std::move(*sub_res)};
    } catch (...) {
        return nullptr;
    }
}

void vbi_ipc_sub_destroy(vbi_ipc_sub_t* sub) { delete sub; }

int vbi_ipc_sub_receive(vbi_ipc_sub_t* sub, void* out_hdr_64b, void* out_payload,
                        size_t payload_cap, size_t* out_payload_len) {
    if (sub == nullptr) {
        return -1;
    }
    try {
        for (;;) {
            auto maybe = sub->sub.receive();
            if (!maybe.has_value()) {
                return -1;
            }
            if (!maybe->has_value()) {
                return 0;
            }
            const auto& sample = **maybe;
            const auto& hdr = sample.user_header();
            if (!vbi::valid_header(hdr)) {
                continue;
            }
            const auto slice = sample.payload();
            const size_t raw_len = slice.number_of_bytes();
            const size_t effective_len =
                (hdr.payload_bytes != 0U && static_cast<size_t>(hdr.payload_bytes) <= raw_len)
                    ? static_cast<size_t>(hdr.payload_bytes)
                    : raw_len;

            if (out_payload_len != nullptr) {
                *out_payload_len = effective_len;
            }
            if (out_hdr_64b != nullptr) {
                std::memcpy(out_hdr_64b, &hdr, sizeof(vbi::MsgHeader));
            }
            if (effective_len > payload_cap || (effective_len > 0U && out_payload == nullptr)) {
                return -2;
            }
            if (effective_len > 0U && slice.data() != nullptr) {
                std::memcpy(out_payload, slice.data(), effective_len);
            }
            vbi::trace::on_receive(sub->topic, hdr);
            return 1;
        }
    } catch (...) {
        return -1;
    }
}

int vbi_trace_init(int in_process, size_t ring_capacity) {
    vbi::trace::TraceOptions topts;
    topts.in_process = (in_process != 0);
    if (ring_capacity > 0U) {
        topts.ring_capacity = ring_capacity;
    }
    return vbi::trace::init(topts) ? 1 : 0;
}

size_t vbi_trace_export_pending(size_t max_records) {
    return (max_records > 0U) ? vbi::trace::export_pending(max_records)
                              : vbi::trace::export_pending();
}

void vbi_trace_shutdown(void) { vbi::trace::shutdown(); }

} // extern "C"
