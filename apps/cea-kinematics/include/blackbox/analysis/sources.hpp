#pragma once

// The two places analysis input comes from. Both feed the same Analyzer; neither writes anything anywhere.
//   * analyze_recording: reads a stored .cear session through the existing RecordingReader (read-only; the file is never modified).
//   * LiveAnalysis: subscribes to the existing TopicBus as the calling principal, so tenant and policy boundaries are exactly
//     those of any other subscriber, and keeps a bounded rolling window. It never publishes and never touches the pump thread:
//     it is drained by whoever asks for a snapshot (the gateway's connection thread).

#include "blackbox/analysis/analyzer.hpp"
#include "blackbox/recording/reader.hpp"
#include "blackbox/robotics/bus.hpp"

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>

namespace blackbox::analysis {

struct RecordingAnalysisOptions {
    Config config{};
    std::uint64_t max_messages{2'000'000};
    std::chrono::milliseconds time_budget{20'000};  ///< analysis stops (and says so) when exceeded
    const std::atomic<bool>* cancel{nullptr};       ///< when it becomes true the read stops at the next message and the report says "cancelled"
};

/// Deterministic: the same recording always yields the same report (wall-clock limits aside: a truncated report says so).
[[nodiscard]] Report analyze_recording(recording::RecordingReader& reader, const RecordingAnalysisOptions& options = {});

/// Defaults for live analysis: rolling windows of the newest 4096 samples per channel.
[[nodiscard]] Config live_config();

class LiveAnalysis {
public:
    LiveAnalysis(robotics::TopicBus& bus, policy::Principal who, Config config = live_config());
    ~LiveAnalysis();
    LiveAnalysis(const LiveAnalysis&) = delete;
    LiveAnalysis& operator=(const LiveAnalysis&) = delete;

    /// Subscribes to topics the principal can see and folds in everything queued so far. Bounded work per call.
    void pump();
    /// pump() then the report as JSON (mode "live", source = tenant).
    [[nodiscard]] std::string snapshot_json();
    [[nodiscard]] Report snapshot();
    void reset();

    static constexpr std::size_t kMaxSubscriptions = 48;
    static constexpr std::size_t kQueue = 64;  ///< per topic: at 10 Hz a 230 KB LiDAR cloud costs at most ~15 MB while nobody drains
    static constexpr std::size_t kDrainPerPump = 2048;

private:
    robotics::TopicBus& bus_;
    policy::Principal who_;
    Config config_;
    std::mutex mutex_;
    std::map<std::string, std::shared_ptr<robotics::Subscription>> subs_;
    Analyzer analyzer_;
};

}  // namespace blackbox::analysis
