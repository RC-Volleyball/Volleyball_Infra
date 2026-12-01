#pragma once

#include <cstdint>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include "iox2/iceoryx2.hpp"
#include "vbi/meta.hpp"

namespace vbi {

inline constexpr const char* kAttrEncoding = "vbi.encoding";
inline constexpr const char* kAttrSchema = "vbi.schema";
inline constexpr const char* kAttrSchemaHash = "vbi.schema_hash";

/// Static service metadata stored in iceoryx2 service attributes.
struct ServiceDescriptor {
    std::string encoding;
    std::string schema;
    std::string schema_hash;
};

inline bool operator==(const ServiceDescriptor& lhs, const ServiceDescriptor& rhs) noexcept {
    return lhs.encoding == rhs.encoding && lhs.schema == rhs.schema &&
           lhs.schema_hash == rhs.schema_hash;
}

inline bool operator!=(const ServiceDescriptor& lhs, const ServiceDescriptor& rhs) noexcept {
    return !(lhs == rhs);
}

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawService = iox2::PortFactoryPublishSubscribe<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawPublisher = iox2::Publisher<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawSubscriber = iox2::Subscriber<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawSample = iox2::Sample<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawSampleMut = iox2::SampleMut<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

template <iox2::ServiceType S = iox2::ServiceType::Ipc>
using RawSampleMutUninit = iox2::SampleMutUninit<S, iox2::bb::Slice<uint8_t>, MsgHeader>;

/// Optional QoS and layout overrides for open_or_create_pub_sub.
struct PubSubOptions {
    std::optional<uint64_t> payload_alignment{64U};
    std::optional<bool> enable_safe_overflow;
    std::optional<uint64_t> history_size;
    std::optional<uint64_t> max_nodes;
    std::optional<uint64_t> max_publishers;
    std::optional<uint64_t> max_subscribers;
    std::optional<uint64_t> subscriber_max_buffer_size;
    std::optional<uint64_t> subscriber_max_borrowed_samples;
};

namespace detail {

inline auto to_attr_key(const char* key) -> iox2::Attribute::Key {
    auto maybe_key = iox2::Attribute::Key::from_utf8_null_terminated_unchecked(key);
    if (!maybe_key.has_value()) {
        throw std::invalid_argument("invalid iceoryx2 attribute key");
    }
    return *maybe_key;
}

inline auto to_attr_value(std::string_view value) -> iox2::Attribute::Value {
    if (value.size() > iox2::Attribute::Value::capacity()) {
        throw std::invalid_argument("attribute value exceeds iceoryx2 capacity");
    }
    std::string nul_terminated(value);
    auto maybe_val =
        iox2::Attribute::Value::from_utf8_null_terminated_unchecked(nul_terminated.c_str());
    if (!maybe_val.has_value()) {
        throw std::invalid_argument("attribute value contains unsupported non-ASCII or NUL byte");
    }
    return *maybe_val;
}

template <typename AttributeSetLike>
inline auto read_descriptor_impl(const AttributeSetLike& attrs) -> ServiceDescriptor {
    ServiceDescriptor desc;
    const uint64_t count = attrs.number_of_attributes();
    for (uint64_t i = 0; i < count; ++i) {
        const auto attr = attrs[i];
        const auto key = attr.key();
        const auto val = attr.value();
        const std::string_view key_sv(key.unchecked_access().c_str(), key.size());
        const std::string_view val_sv(val.unchecked_access().c_str(), val.size());
        if (key_sv == kAttrEncoding) {
            desc.encoding.assign(val_sv);
        } else if (key_sv == kAttrSchema) {
            desc.schema.assign(val_sv);
        } else if (key_sv == kAttrSchemaHash) {
            desc.schema_hash.assign(val_sv);
        }
    }
    return desc;
}

template <typename AttrTarget, typename Method>
inline void apply_descriptor(AttrTarget& target, Method method, const ServiceDescriptor& desc,
                             const char* err_ctx) {
    const struct Entry {
        const char* key;
        std::string_view value;
    } entries[] = {
        {kAttrEncoding, desc.encoding},
        {kAttrSchema, desc.schema},
        {kAttrSchemaHash, desc.schema_hash},
    };
    for (const auto& entry : entries) {
        if (!entry.value.empty()) {
            if (!(target.*method)(to_attr_key(entry.key), to_attr_value(entry.value)).has_value()) {
                throw std::invalid_argument(err_ctx);
            }
        }
    }
}

} // namespace detail

/// Build an AttributeVerifier encoding non-empty ServiceDescriptor metadata.
inline auto make_attributes(const ServiceDescriptor& desc) -> iox2::AttributeVerifier {
    iox2::AttributeVerifier verifier;
    detail::apply_descriptor(verifier, &iox2::AttributeVerifier::require, desc,
                             "failed to require vbi descriptor attribute");
    return verifier;
}

/// Build an AttributeSpecifier for create_with_attributes callers.
inline auto make_attribute_specifier(const ServiceDescriptor& desc) -> iox2::AttributeSpecifier {
    iox2::AttributeSpecifier specifier;
    detail::apply_descriptor(specifier, &iox2::AttributeSpecifier::define, desc,
                             "failed to define vbi descriptor attribute");
    return specifier;
}

/// Extract ServiceDescriptor fields from an iceoryx2 AttributeSetView.
inline auto read_descriptor(const iox2::AttributeSetView& attrs) -> ServiceDescriptor {
    return detail::read_descriptor_impl(attrs);
}

/// Extract ServiceDescriptor fields from an owned iceoryx2 AttributeSet.
inline auto read_descriptor(const iox2::AttributeSet& attrs) -> ServiceDescriptor {
    return detail::read_descriptor_impl(attrs);
}

/// Open or create a native iceoryx2 pub-sub service with Slice<uint8_t> + MsgHeader user_header.
/// Uses the readable topic string directly as the iceoryx2 ServiceName (no topic hashing).
template <iox2::ServiceType S = iox2::ServiceType::Ipc>
inline auto open_or_create_pub_sub(const iox2::Node<S>& node, std::string_view topic,
                                   const ServiceDescriptor& desc, const PubSubOptions& opts = {})
    -> iox2::bb::Expected<RawService<S>, iox2::PublishSubscribeOpenOrCreateError> {
    const std::string topic_str(topic);
    auto service_name = iox2::ServiceName::create(topic_str.c_str());
    if (!service_name.has_value()) {
        return iox2::bb::err(iox2::PublishSubscribeOpenOrCreateError::OpenInternalFailure);
    }

    auto verifier = make_attributes(desc);
    auto builder = node.service_builder(*service_name)
                       .template publish_subscribe<iox2::bb::Slice<uint8_t>>()
                       .template user_header<MsgHeader>();

    if (opts.payload_alignment.has_value()) {
        std::move(builder).payload_alignment(*opts.payload_alignment);
    }
    if (opts.enable_safe_overflow.has_value()) {
        std::move(builder).enable_safe_overflow(*opts.enable_safe_overflow);
    }
    if (opts.history_size.has_value()) {
        std::move(builder).history_size(*opts.history_size);
    }
    if (opts.max_nodes.has_value()) {
        std::move(builder).max_nodes(*opts.max_nodes);
    }
    if (opts.max_publishers.has_value()) {
        std::move(builder).max_publishers(*opts.max_publishers);
    }
    if (opts.max_subscribers.has_value()) {
        std::move(builder).max_subscribers(*opts.max_subscribers);
    }
    if (opts.subscriber_max_buffer_size.has_value()) {
        std::move(builder).subscriber_max_buffer_size(*opts.subscriber_max_buffer_size);
    }
    if (opts.subscriber_max_borrowed_samples.has_value()) {
        std::move(builder).subscriber_max_borrowed_samples(*opts.subscriber_max_borrowed_samples);
    }

    return std::move(builder).open_or_create_with_attributes(verifier);
}

/// Loan an uninitialized byte slice sized for POD type T and set payload_bytes.
template <typename T, iox2::ServiceType S, typename UserHeader>
inline auto loan_pod_uninit(iox2::Publisher<S, iox2::bb::Slice<uint8_t>, UserHeader>& publisher)
    -> iox2::bb::Expected<iox2::SampleMutUninit<S, iox2::bb::Slice<uint8_t>, UserHeader>,
                          iox2::LoanError> {
    static_assert(std::is_trivially_copyable<T>::value,
                  "loan_pod_uninit requires a trivially copyable POD type");
    static_assert(std::is_standard_layout<T>::value,
                  "loan_pod_uninit requires a standard-layout POD type");
    auto sample = publisher.loan_slice_uninit(sizeof(T));
    if (sample.has_value()) {
        if constexpr (std::is_same<UserHeader, MsgHeader>::value) {
            sample->user_header_mut().payload_bytes = static_cast<uint32_t>(sizeof(T));
        }
    }
    return sample;
}

/// Return mutable typed pointer to an uninitialized POD sample if sized and aligned.
template <typename T, iox2::ServiceType S, typename UserHeader>
inline auto pod_ptr_mut(iox2::SampleMutUninit<S, iox2::bb::Slice<uint8_t>, UserHeader>& sample)
    -> T* {
    static_assert(std::is_trivially_copyable<T>::value,
                  "pod_ptr_mut requires a trivially copyable POD type");
    static_assert(std::is_standard_layout<T>::value,
                  "pod_ptr_mut requires a standard-layout POD type");
    auto payload = sample.payload_mut();
    if (payload.number_of_bytes() < sizeof(T)) {
        return nullptr;
    }
    auto* ptr = payload.data();
    if (ptr == nullptr || (reinterpret_cast<std::uintptr_t>(ptr) % alignof(T)) != 0U) {
        return nullptr;
    }
    return reinterpret_cast<T*>(ptr);
}

/// Interpret an immutable byte slice as POD type T if sized and aligned; else nullptr.
template <typename T>
inline auto as_pod(iox2::bb::ImmutableSlice<uint8_t> slice) noexcept -> const T* {
    static_assert(std::is_trivially_copyable<T>::value,
                  "as_pod requires a trivially copyable POD type");
    static_assert(std::is_standard_layout<T>::value, "as_pod requires a standard-layout POD type");
    if (slice.number_of_bytes() < sizeof(T)) {
        return nullptr;
    }
    const auto* ptr = slice.data();
    if (ptr == nullptr || (reinterpret_cast<std::uintptr_t>(ptr) % alignof(T)) != 0U) {
        return nullptr;
    }
    return reinterpret_cast<const T*>(ptr);
}

/// Interpret a received sample's payload slice as POD type T if sized and aligned; else nullptr.
template <typename T, iox2::ServiceType S, typename UserHeader>
inline auto as_pod(const iox2::Sample<S, iox2::bb::Slice<uint8_t>, UserHeader>& sample) noexcept
    -> const T* {
    return as_pod<T>(sample.payload());
}

} // namespace vbi
