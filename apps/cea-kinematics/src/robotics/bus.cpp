#include "blackbox/robotics/bus.hpp"

#include <algorithm>

namespace blackbox::robotics {

std::vector<Message> Subscription::poll(std::size_t max) {
    const std::lock_guard lock(mutex_);
    std::vector<Message> out;
    while (!queue_.empty() && out.size() < max) {
        out.push_back(std::move(queue_.front()));
        queue_.pop_front();
    }
    return out;
}
std::size_t Subscription::pending() const { const std::lock_guard l(mutex_); return queue_.size(); }
std::uint64_t Subscription::dropped() const { const std::lock_guard l(mutex_); return dropped_; }
std::uint64_t Subscription::rejected() const { const std::lock_guard l(mutex_); return rejected_; }
void Subscription::close() { const std::lock_guard l(mutex_); closed_ = true; queue_.clear(); }
bool Subscription::closed() const { const std::lock_guard l(mutex_); return closed_; }

std::error_code Subscription::push(const Message& m) {
    const std::lock_guard lock(mutex_);
    if (closed_) return RoboticsErrc::closed;
    if (queue_.size() >= options_.queue_capacity) {
        if (options_.overflow == OverflowPolicy::reject || queue_.empty()) {
            ++rejected_;
            return RoboticsErrc::backpressure;
        }
        queue_.pop_front();
        ++dropped_;
    }
    queue_.push_back(m);
    return {};
}

TopicBus::TopicBus(AccessControl& access, DeviceRegistry& registry, std::function<std::int64_t()> clock_ns)
    : access_(access), registry_(registry), clock_ns_(std::move(clock_ns)) {}

std::error_code TopicBus::register_topic(const policy::Principal& caller, TopicInfo info) {
    if (info.name.size() < 2 || info.name.size() > 256 || info.name.front() != '/' || info.schema.empty() ||
        !valid_identifier(info.device_id))
        return RoboticsErrc::invalid_argument;
    const std::optional<DeviceRecord> dev = registry_.peek(info.device_id);
    if (!dev) return RoboticsErrc::not_found;
    if (info.tenant.empty()) info.tenant = dev->definition.tenant;
    if (info.tenant != dev->definition.tenant) return RoboticsErrc::invalid_argument;
    if (auto ec = access_.authorize(caller, "topic.register", "topic/" + info.name, info.tenant)) return ec;
    {
        const std::lock_guard lock(mutex_);
        Topic t;
        t.info = info;
        if (!topics_.try_emplace(info.name, std::move(t)).second) return RoboticsErrc::already_exists;
    }
    access_.audit(caller, "topic.register", "topic/" + info.name, "ok");
    return {};
}

std::size_t TopicBus::remove_device_topics(std::string_view device_id) {
    std::vector<std::shared_ptr<Subscription>> to_close;
    std::size_t removed = 0;
    {
        const std::lock_guard lock(mutex_);
        for (auto it = topics_.begin(); it != topics_.end();) {
            if (it->second.info.device_id != device_id) {
                ++it;
                continue;
            }
            for (auto& weak : it->second.subscribers)
                if (auto sub = weak.lock()) to_close.push_back(std::move(sub));
            it = topics_.erase(it);
            ++removed;
        }
    }
    for (auto& sub : to_close) sub->close();  // outside the bus lock
    return removed;
}

std::vector<TopicInfo> TopicBus::topics(const policy::Principal& caller) const {
    std::vector<TopicInfo> all;
    {
        const std::lock_guard lock(mutex_);
        for (const auto& [n, t] : topics_) all.push_back(t.info);
    }
    std::erase_if(all, [&](const TopicInfo& i) { return access_.authorize(caller, "topic.subscribe", "topic/" + i.name, i.tenant); });
    return all;
}

std::error_code TopicBus::publish(const policy::Principal& caller, Message m) {
    TopicInfo info;
    {
        const std::lock_guard lock(mutex_);
        const auto it = topics_.find(m.topic);
        if (it == topics_.end()) return RoboticsErrc::topic_unknown;
        info = it->second.info;
    }
    if (auto ec = access_.authorize(caller, "topic.publish", "topic/" + info.name, info.tenant)) return ec;
    if (m.device_id != info.device_id) return RoboticsErrc::invalid_message;
    if (m.schema != info.schema) return RoboticsErrc::schema_mismatch;
    if (adapters::has_errors(validate(m))) return RoboticsErrc::invalid_message;
    const std::optional<DeviceRecord> dev = registry_.peek(m.device_id);
    if (!dev) return RoboticsErrc::not_found;
    if (dev->state != LifecycleState::connected && dev->state != LifecycleState::active) return RoboticsErrc::not_active;
    if (m.receive_ns == 0) m.receive_ns = clock_ns_();

    std::vector<std::shared_ptr<Subscription>> targets;
    {
        const std::lock_guard lock(mutex_);
        const auto it = topics_.find(m.topic);
        if (it == topics_.end()) return RoboticsErrc::topic_unknown;
        m.sequence = it->second.next_sequence++;
        auto& subs = it->second.subscribers;
        for (auto i = subs.begin(); i != subs.end();) {
            if (auto s = i->lock(); s && !s->closed()) { targets.push_back(std::move(s)); ++i; }
            else i = subs.erase(i);
        }
    }
    {
        std::vector<Tap> taps;
        {
            const std::lock_guard lock(tap_mutex_);
            for (const auto& [id, t] : taps_) taps.push_back(t);
        }
        for (const Tap& t : taps) t(info, m);
    }
    std::error_code result;
    for (const auto& s : targets)  // outside the bus lock: a subscriber can never stall other topics
        if (auto ec = s->push(m); ec == RoboticsErrc::backpressure) result = ec;
    return result;
}

std::size_t TopicBus::add_tap(Tap tap) {
    const std::lock_guard lock(tap_mutex_);
    taps_.emplace(next_tap_, std::move(tap));
    return next_tap_++;
}

void TopicBus::remove_tap(std::size_t handle) {
    const std::lock_guard lock(tap_mutex_);
    taps_.erase(handle);
}

Result<std::shared_ptr<Subscription>> TopicBus::subscribe(const policy::Principal& caller, std::string_view topic,
                                                          SubscribeOptions options) {
    if (options.queue_capacity == 0 || options.queue_capacity > (1u << 20)) return std::error_code(RoboticsErrc::invalid_argument);
    const std::lock_guard lock(mutex_);
    const auto it = topics_.find(topic);
    if (it == topics_.end()) return std::error_code(RoboticsErrc::topic_unknown);
    if (auto ec = access_.authorize(caller, "topic.subscribe", "topic/" + it->second.info.name, it->second.info.tenant))
        return ec;
    auto sub = std::make_shared<Subscription>(it->second.info.name, options);
    it->second.subscribers.push_back(sub);
    return sub;
}

}  // namespace blackbox::robotics
