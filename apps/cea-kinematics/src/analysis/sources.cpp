#include "blackbox/analysis/sources.hpp"

namespace blackbox::analysis {

Report analyze_recording(recording::RecordingReader& reader, const RecordingAnalysisOptions& options) {
    Analyzer analyzer(options.config);
    const recording::SessionInfo& info = reader.info();
    RecordingQuality q;
    q.analysed = true;
    q.state = std::string(recording::to_string(info.state));
    q.messages_expected = reader.message_count();
    q.dropped_by_recorder = info.dropped;
    q.recorder_gaps = info.gaps.size();
    q.file_bytes = info.file_bytes;
    q.topics = info.topics.size();
    q.duration_s = info.end_ns > info.start_ns ? static_cast<double>(info.end_ns - info.start_ns) / 1e9 : 0.0;
    const auto deadline = std::chrono::steady_clock::now() + options.time_budget;
    const std::size_t n = reader.message_count();
    for (std::size_t i = 0; i < n; ++i) {
        if (q.messages_read + q.read_errors >= options.max_messages) {
            q.truncated = true;
            q.truncation_reason = "message limit reached";
            break;
        }
        if (options.cancel != nullptr && options.cancel->load(std::memory_order_relaxed)) {
            q.truncated = true;
            q.truncation_reason = "cancelled";
            break;
        }
        if ((i & 255) == 0 && std::chrono::steady_clock::now() > deadline) {
            q.truncated = true;
            q.truncation_reason = "time budget exceeded";
            break;
        }
        auto r = reader.read(i);  // read-only: verifies the checksum and decodes; nothing is written
        if (auto* m = std::get_if<robotics::Message>(&r)) {
            ++q.messages_read;
            analyzer.feed(*m);
        } else {
            ++q.read_errors;
        }
    }
    analyzer.set_recording_quality(std::move(q));
    return analyzer.report();
}

Config live_config() {
    Config c;
    c.rolling = true;
    c.max_samples_per_channel = 4096;
    c.max_anomalies = 200;
    return c;
}

LiveAnalysis::LiveAnalysis(robotics::TopicBus& bus, policy::Principal who, Config config)
    : bus_(bus), who_(std::move(who)), config_(config), analyzer_(config) {}

LiveAnalysis::~LiveAnalysis() {
    const std::lock_guard lock(mutex_);
    for (auto& [topic, sub] : subs_) sub->close();
}

void LiveAnalysis::pump() {
    const std::lock_guard lock(mutex_);
    for (auto it = subs_.begin(); it != subs_.end();) {  // drop subscriptions closed by device removal; they are re-created if the topic returns
        if (it->second->closed()) it = subs_.erase(it);
        else ++it;
    }
    for (const robotics::TopicInfo& t : bus_.topics(who_)) {
        if (subs_.size() >= kMaxSubscriptions) break;
        if (subs_.contains(t.name) || t.schema == "CameraFrame") continue;
        auto s = bus_.subscribe(who_, t.name, {kQueue, robotics::OverflowPolicy::drop_oldest});
        if (auto* sub = std::get_if<std::shared_ptr<robotics::Subscription>>(&s)) subs_[t.name] = *sub;
    }
    for (auto& [topic, sub] : subs_)
        for (const robotics::Message& m : sub->poll(kDrainPerPump)) analyzer_.feed(m);
}

Report LiveAnalysis::snapshot() {
    pump();
    const std::lock_guard lock(mutex_);
    return analyzer_.report();
}

std::string LiveAnalysis::snapshot_json() { return to_json(snapshot(), "live", who_.tenant); }

void LiveAnalysis::reset() {
    const std::lock_guard lock(mutex_);
    analyzer_ = Analyzer(config_);
}

}  // namespace blackbox::analysis
