#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

extern "C" {
struct rcl_serialized_message_t {
    uint8_t* buffer{nullptr};
    std::size_t buffer_length{0U};
    std::size_t buffer_capacity{0U};
};
}

namespace rclcpp {

class SerializedMessage {
  public:
    SerializedMessage() = default;

    explicit SerializedMessage(std::size_t initial_capacity) : storage_(initial_capacity, 0U) {
        sync_rcl();
    }

    SerializedMessage(const SerializedMessage& other)
        : storage_(other.storage_), length_(other.rcl_msg_.buffer_length) {
        sync_rcl();
    }

    SerializedMessage(SerializedMessage&& other) noexcept
        : storage_(std::move(other.storage_)), length_(other.rcl_msg_.buffer_length) {
        other.length_ = 0U;
        other.rcl_msg_.buffer_length = 0U;
        other.sync_rcl();
        sync_rcl();
    }

    SerializedMessage& operator=(const SerializedMessage& other) {
        if (this != &other) {
            storage_ = other.storage_;
            length_ = other.rcl_msg_.buffer_length;
            sync_rcl();
        }
        return *this;
    }

    SerializedMessage& operator=(SerializedMessage&& other) noexcept {
        if (this != &other) {
            storage_ = std::move(other.storage_);
            length_ = other.rcl_msg_.buffer_length;
            other.length_ = 0U;
            other.rcl_msg_.buffer_length = 0U;
            other.sync_rcl();
            sync_rcl();
        }
        return *this;
    }

    rcl_serialized_message_t& get_rcl_serialized_message() noexcept { return rcl_msg_; }

    const rcl_serialized_message_t& get_rcl_serialized_message() const noexcept { return rcl_msg_; }

    std::size_t size() const noexcept { return rcl_msg_.buffer_length; }
    std::size_t capacity() const noexcept { return storage_.size(); }

    void reserve(std::size_t new_capacity) {
        length_ = rcl_msg_.buffer_length;
        if (new_capacity > storage_.size()) {
            storage_.resize(new_capacity, 0U);
            sync_rcl();
        }
    }

  private:
    void sync_rcl() noexcept {
        rcl_msg_.buffer = storage_.empty() ? nullptr : storage_.data();
        rcl_msg_.buffer_capacity = storage_.size();
        rcl_msg_.buffer_length = (length_ <= storage_.size()) ? length_ : storage_.size();
    }

    std::vector<uint8_t> storage_;
    std::size_t length_{0U};
    rcl_serialized_message_t rcl_msg_{};
};

struct Duration {
    double seconds{0.0};

    static Duration from_seconds(double value) noexcept { return {value}; }
};

struct KeepLast {
    explicit KeepLast(std::size_t value) noexcept : depth(value) {}
    std::size_t depth{10U};
};

class QoS {
  public:
    explicit QoS(KeepLast history) noexcept : depth_(history.depth) {}
    explicit QoS(std::size_t depth) noexcept : depth_(depth) {}

    QoS& reliable() noexcept {
        reliable_ = true;
        return *this;
    }
    QoS& best_effort() noexcept {
        reliable_ = false;
        return *this;
    }
    QoS& durability_volatile() noexcept {
        volatile_ = true;
        return *this;
    }
    QoS& transient_local() noexcept {
        volatile_ = false;
        return *this;
    }
    QoS& deadline(Duration value) noexcept {
        deadline_seconds_ = value.seconds;
        return *this;
    }

    std::size_t depth() const noexcept { return depth_; }
    bool is_reliable() const noexcept { return reliable_; }

  private:
    std::size_t depth_{10U};
    bool reliable_{true};
    bool volatile_{true};
    double deadline_seconds_{0.0};
};

struct PublisherOptions {};

struct SubscriptionOptions {
    bool ignore_local_publications{false};
};

namespace detail {

struct SubscriptionEntry {
    uint64_t node_id{0U};
    std::string topic;
    std::string type;
    bool reliable{true};
    bool ignore_local_publications{false};
    std::function<void(std::shared_ptr<SerializedMessage>)> callback;
    std::atomic<bool> alive{true};
};

struct QueuedDelivery {
    std::weak_ptr<SubscriptionEntry> sub;
    std::shared_ptr<SerializedMessage> msg;
};

class InProcessBus {
  public:
    static InProcessBus& instance() {
        static InProcessBus bus;
        return bus;
    }

    uint64_t next_node_id() noexcept {
        return next_node_id_.fetch_add(1U, std::memory_order_relaxed);
    }

    void reset() {
        std::lock_guard<std::mutex> lock(mu_);
        topic_subs_.clear();
        node_queues_.clear();
        published_counts_.clear();
    }

    void add_subscription(const std::shared_ptr<SubscriptionEntry>& entry) {
        std::lock_guard<std::mutex> lock(mu_);
        topic_subs_[entry->topic].push_back(entry);
    }

    void remove_node(uint64_t node_id) {
        std::lock_guard<std::mutex> lock(mu_);
        node_queues_.erase(node_id);
        for (auto& kv : topic_subs_) {
            auto& vec = kv.second;
            vec.erase(std::remove_if(vec.begin(), vec.end(),
                                     [node_id](const std::weak_ptr<SubscriptionEntry>& wp) {
                                         auto sp = wp.lock();
                                         return !sp || sp->node_id == node_id;
                                     }),
                      vec.end());
        }
    }

    void publish(uint64_t pub_node_id, const std::string& topic, const std::string& type,
                 bool pub_reliable, const SerializedMessage& msg) {
        std::lock_guard<std::mutex> lock(mu_);
        ++published_counts_[topic];
        auto it = topic_subs_.find(topic);
        if (it == topic_subs_.end()) {
            return;
        }
        auto shared_copy = std::make_shared<SerializedMessage>(msg);
        auto& subs = it->second;
        subs.erase(
            std::remove_if(subs.begin(), subs.end(),
                           [](const std::weak_ptr<SubscriptionEntry>& wp) { return wp.expired(); }),
            subs.end());
        for (const auto& wp : subs) {
            auto sp = wp.lock();
            if (!sp || !sp->alive.load(std::memory_order_acquire)) {
                continue;
            }
            if (!sp->type.empty() && !type.empty() && sp->type != type) {
                continue;
            }
            // Match DDS QoS: a Reliable subscription cannot match a BestEffort publisher.
            if (sp->reliable && !pub_reliable) {
                continue;
            }
            if (sp->ignore_local_publications && sp->node_id == pub_node_id) {
                continue;
            }
            node_queues_[sp->node_id].push_back(QueuedDelivery{sp, shared_copy});
        }
    }

    std::vector<QueuedDelivery> drain_node(uint64_t node_id) {
        std::lock_guard<std::mutex> lock(mu_);
        std::vector<QueuedDelivery> out;
        auto it = node_queues_.find(node_id);
        if (it == node_queues_.end()) {
            return out;
        }
        out.reserve(it->second.size());
        while (!it->second.empty()) {
            out.push_back(std::move(it->second.front()));
            it->second.pop_front();
        }
        return out;
    }

    std::size_t published_count(const std::string& topic) {
        std::lock_guard<std::mutex> lock(mu_);
        auto it = published_counts_.find(topic);
        return (it != published_counts_.end()) ? it->second : 0U;
    }

  private:
    std::mutex mu_;
    std::atomic<uint64_t> next_node_id_{1U};
    std::unordered_map<std::string, std::vector<std::weak_ptr<SubscriptionEntry>>> topic_subs_;
    std::unordered_map<uint64_t, std::deque<QueuedDelivery>> node_queues_;
    std::unordered_map<std::string, std::size_t> published_counts_;
};

} // namespace detail

namespace fake {

inline void reset_bus() { detail::InProcessBus::instance().reset(); }

inline std::size_t topic_publish_count(const std::string& topic) {
    return detail::InProcessBus::instance().published_count(topic);
}

} // namespace fake

class GenericPublisher {
  public:
    using SharedPtr = std::shared_ptr<GenericPublisher>;

    GenericPublisher(uint64_t node_id, std::string topic, std::string type, QoS qos)
        : node_id_(node_id), topic_(std::move(topic)), type_(std::move(type)), qos_(qos) {}

    void publish(const SerializedMessage& msg) {
        detail::InProcessBus::instance().publish(node_id_, topic_, type_, qos_.is_reliable(), msg);
    }

    const std::string& get_topic_name() const noexcept { return topic_; }
    const std::string& get_topic_type() const noexcept { return type_; }
    const QoS& qos() const noexcept { return qos_; }

  private:
    uint64_t node_id_{0U};
    std::string topic_;
    std::string type_;
    QoS qos_;
};

class GenericSubscription {
  public:
    using SharedPtr = std::shared_ptr<GenericSubscription>;

    explicit GenericSubscription(std::shared_ptr<detail::SubscriptionEntry> entry)
        : entry_(std::move(entry)) {}

    ~GenericSubscription() {
        if (entry_) {
            entry_->alive.store(false, std::memory_order_release);
        }
    }

    const std::string& get_topic_name() const noexcept { return entry_->topic; }

  private:
    std::shared_ptr<detail::SubscriptionEntry> entry_;
};

class Node {
  public:
    using SharedPtr = std::shared_ptr<Node>;

    explicit Node(std::string name)
        : name_(std::move(name)), node_id_(detail::InProcessBus::instance().next_node_id()) {}

    ~Node() { detail::InProcessBus::instance().remove_node(node_id_); }

    static SharedPtr make_shared(const std::string& name) { return std::make_shared<Node>(name); }

    GenericPublisher::SharedPtr
    create_generic_publisher(const std::string& topic_name, const std::string& topic_type,
                             const QoS& qos, const PublisherOptions& = PublisherOptions{}) {
        return std::make_shared<GenericPublisher>(node_id_, topic_name, topic_type, qos);
    }

    template <typename CallbackT>
    GenericSubscription::SharedPtr
    create_generic_subscription(const std::string& topic_name, const std::string& topic_type,
                                const QoS& qos, CallbackT&& callback,
                                const SubscriptionOptions& options = SubscriptionOptions{}) {
        auto entry = std::make_shared<detail::SubscriptionEntry>();
        entry->node_id = node_id_;
        entry->topic = topic_name;
        entry->type = topic_type;
        entry->reliable = qos.is_reliable();
        entry->ignore_local_publications = options.ignore_local_publications;
        entry->callback = std::forward<CallbackT>(callback);
        detail::InProcessBus::instance().add_subscription(entry);
        subs_.push_back(entry);
        return std::make_shared<GenericSubscription>(entry);
    }

    const std::string& get_name() const noexcept { return name_; }
    uint64_t fake_node_id() const noexcept { return node_id_; }

  private:
    std::string name_;
    uint64_t node_id_{0U};
    std::vector<std::shared_ptr<detail::SubscriptionEntry>> subs_;
};

inline std::atomic<bool>& context_ok_flag() noexcept {
    static std::atomic<bool> ok_flag{false};
    return ok_flag;
}

inline void init(int, const char* const*) {
    context_ok_flag().store(true, std::memory_order_release);
}

inline std::vector<std::string> remove_ros_arguments(int argc, char const* const* argv) {
    std::vector<std::string> out;
    if (argc <= 0 || argv == nullptr) {
        return out;
    }
    out.emplace_back(argv[0]);
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--ros-args") {
            while (++i < argc && std::string(argv[i]) != "--") {
            }
            continue;
        }
        out.emplace_back(argv[i]);
    }
    return out;
}

inline bool ok() noexcept { return context_ok_flag().load(std::memory_order_acquire); }

inline void shutdown() noexcept { context_ok_flag().store(false, std::memory_order_release); }

inline void spin_some(const Node::SharedPtr& node) {
    if (!node) {
        return;
    }
    auto deliveries = detail::InProcessBus::instance().drain_node(node->fake_node_id());
    for (auto& item : deliveries) {
        auto sub = item.sub.lock();
        if (sub && sub->alive.load(std::memory_order_acquire) && sub->callback) {
            sub->callback(item.msg);
        }
    }
}

} // namespace rclcpp
