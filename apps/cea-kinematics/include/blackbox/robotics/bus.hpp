#pragma once

// bb-robotics / bus: in-process topic registry and publish/subscribe with bounded queues.
//
// Scope: this is the *local* fan-out point. It is deliberately not a distributed broker:
// cross-process delivery reuses CloudCaisson-RPC (bb-wire) by carrying encode(Message) as the
// stream payload; no second transport is built here.
//
// Delivery: subscribers pull (poll()), so a slow consumer can never block a publisher or run
// code under the bus lock. Backpressure is per subscription: `reject` (publish reports
// RoboticsErrc::backpressure and the message is not queued for that subscriber) or
// `drop_oldest` (counted). Messages share their blob by pointer; Message timestamps are never
// modified, only `receive_ns` (if unset) and `sequence` (per topic) are assigned.

#include "blackbox/robotics/access.hpp"
#include "blackbox/robotics/registry.hpp"
#include "blackbox/robotics/telemetry.hpp"

#include <deque>
#include <memory>
#include <mutex>

namespace blackbox::robotics {

struct TopicInfo {
    std::string name;       ///< Starts with '/', e.g. "/rover-1/lidar".
    std::string schema;     ///< Required Message::schema.
    std::string device_id;  ///< The only device allowed to publish.
    std::string tenant;
};

enum class OverflowPolicy : std::uint8_t { reject, drop_oldest };

struct SubscribeOptions {
    std::size_t queue_capacity{256};
    OverflowPolicy overflow{OverflowPolicy::reject};
};

class Subscription {
public:
    Subscription(std::string topic, SubscribeOptions options) : topic_(std::move(topic)), options_(options) {}
    /// Removes and returns up to `max` queued messages (oldest first).
    [[nodiscard]] std::vector<Message> poll(std::size_t max = SIZE_MAX);
    [[nodiscard]] std::size_t pending() const;
    [[nodiscard]] std::uint64_t dropped() const;   ///< drop_oldest evictions
    [[nodiscard]] std::uint64_t rejected() const;  ///< reject-policy refusals
    [[nodiscard]] const std::string& topic() const noexcept { return topic_; }
    void close();
    [[nodiscard]] bool closed() const;

private:
    friend class TopicBus;
    [[nodiscard]] std::error_code push(const Message& message);

    std::string topic_;
    SubscribeOptions options_;
    mutable std::mutex mutex_;
    std::deque<Message> queue_;
    std::uint64_t dropped_{0};
    std::uint64_t rejected_{0};
    bool closed_{false};
};

class TopicBus {
public:
    TopicBus(AccessControl& access, DeviceRegistry& registry, std::function<std::int64_t()> clock_ns);

    /// Registers a topic for an existing device of the same tenant. already_exists / not_found / denied.
    [[nodiscard]] std::error_code register_topic(const policy::Principal& caller, TopicInfo info);
    [[nodiscard]] std::vector<TopicInfo> topics(const policy::Principal& caller) const;
    /// Unregisters every topic of `device_id` and closes its subscriptions (device removal). The caller must already
    /// have been authorized for the removal; returns how many topics were removed.
    std::size_t remove_device_topics(std::string_view device_id);

    /// Validates and fans out. Errors: topic_unknown, not_found (device), not_active,
    /// schema_mismatch, invalid_message, denied, backpressure (delivered to the others).
    [[nodiscard]] std::error_code publish(const policy::Principal& caller, Message message);
    /// A tap sees every message that passed validation and was published (after its sequence number was
    /// assigned), with the topic's definition. It runs on the publishing thread, outside the bus lock, and MUST
    /// NOT block (the recorder only enqueues). Returns a handle for remove_tap().
    using Tap = std::function<void(const TopicInfo&, const Message&)>;
    std::size_t add_tap(Tap tap);
    void remove_tap(std::size_t handle);

    [[nodiscard]] Result<std::shared_ptr<Subscription>> subscribe(const policy::Principal& caller, std::string_view topic,
                                                                  SubscribeOptions options = {});

private:
    struct Topic {
        TopicInfo info;
        std::uint64_t next_sequence{1};
        std::vector<std::weak_ptr<Subscription>> subscribers;
    };

    AccessControl& access_;
    DeviceRegistry& registry_;
    std::function<std::int64_t()> clock_ns_;
    mutable std::mutex mutex_;
    std::map<std::string, Topic, std::less<>> topics_;
    mutable std::mutex tap_mutex_;
    std::map<std::size_t, Tap> taps_;
    std::size_t next_tap_{1};
};

}  // namespace blackbox::robotics
