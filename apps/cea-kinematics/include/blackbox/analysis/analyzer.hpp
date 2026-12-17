#pragma once

// The Intelligence analysis engine: consumes robotics::Message values (live from the TopicBus or read back from a .cear
// recording) and produces summaries, explainable anomalies and engineering metrics. It owns no storage and no transport: it is
// a pure, deterministic fold over messages. Feeding the same messages in the same order always yields byte-identical reports.
//
// Metric honesty: names ending in `_estimate` are derived estimates; everything else is a direct measurement of the messages
// that were analysed. Nothing here says anything about real-world sensor accuracy: simulated telemetry stays simulated.

#include "blackbox/analysis/stats.hpp"
#include "blackbox/robotics/telemetry.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string_view>
#include <string>
#include <vector>

namespace blackbox::analysis {

enum class Severity : std::uint8_t { info = 0, warning, critical };
[[nodiscard]] const char* to_string(Severity s) noexcept;

/// Deterministic, configurable thresholds. Defaults are conservative engineering values, not tuned to any one device.
struct Config {
    // sudden deviation: modified z-score of a sample against the median / MAD of the preceding window
    std::size_t window{64};
    std::size_t min_history{20};
    double z_threshold{6.0};
    double lidar_z_threshold{10.0};
    double min_sigma_abs{1e-3};  ///< floor on the robust sigma (also relative: 1e-3 * |median|), so constant signals do not alarm
    // persistent bias: mean of the last `bias_window` samples against the first `bias_window`
    std::size_t bias_window{50};
    double bias_k{5.0};          ///< shift must exceed this many standard errors of the difference of two window means...
    double bias_min_sigmas{1.0}; ///< ...and at least this many baseline standard deviations (statistical significance alone is not enough)
    // GPS
    double hdop_max{2.5};
    std::int64_t satellites_min{6};
    double gps_jump_m{50.0};
    // IMU
    std::size_t stuck_run{30};   ///< identical consecutive readings
    double accel_limit{156.9};   ///< m/s^2 (16 g)
    double gyro_limit{34.9};     ///< rad/s (2000 deg/s)
    // LiDAR
    std::size_t lidar_window{20};
    double lidar_dropout_fraction{0.5};
    double close_range_m{1.5};
    // telemetry
    double latency_ms{250.0};
    double gap_factor{5.0};
    double min_gap_s{0.5};
    // bounds
    std::size_t max_samples_per_channel{200'000};
    std::size_t max_anomalies{1000};
    std::size_t max_topics{256};
    std::size_t max_channels{512};
    bool rolling{false};         ///< keep only the newest samples per channel (live mode) instead of the first max_samples
};

struct Anomaly {
    std::string device, topic, sensor;  ///< sensor = channel name, e.g. "imu.ax", "gps.hdop", "lidar.points", "status"
    std::int64_t timestamp_ns{0};       ///< device timestamp of the sample (receive time when the device gave none)
    std::string category;
    Severity severity{Severity::warning};
    double measured{kNaN};
    double expected_lo{kNaN}, expected_hi{kNaN};  ///< NaN = unbounded on that side
    std::string explanation;
    std::size_t samples{1};  ///< consecutive samples this episode covered
};

struct ChannelReport {
    std::string device, topic, name;
    Summary summary;
    bool truncated{false};
    std::optional<LinearFit> trend;       ///< slope per second over the stored samples
    double drift_per_hour_estimate{kNaN};
    double duration_s{0};
    std::vector<double> spark;            ///< <= 64 bucket means, for plotting
};

struct TopicReport {
    std::string topic, device, schema;
    std::uint64_t count{0};
    RateStats arrival;                    ///< from receive time
    Summary latency_ms;                   ///< receive - device timestamp
    std::uint64_t sequence_lost{0}, sequence_reordered{0};
    double delivery_ratio{kNaN};          ///< count / (count + lost): measured, from sequence numbers
    double delivery_ratio_estimate{kNaN}; ///< count / expected-by-median-period: estimated
    std::size_t missing_timestamps{0};
};

struct FaultEvent {
    double start_s{0};      ///< seconds since the first message of the device
    double end_s{-1};       ///< < 0: still active at the end of the data
    double duration_s{0};
};

struct DeviceReport {
    std::string id;
    std::size_t status_messages{0};
    double observed_s{0};
    double uptime_s{0};
    double availability{kNaN};            ///< uptime / observed, from status messages (1 Hz resolution)
    std::vector<FaultEvent> faults;
    double recovery_mean_s{kNaN}, recovery_max_s{kNaN};
    std::int64_t restarts{0};
    std::int64_t collisions{0};           ///< vehicle model's own counter, increments over the analysed span
    std::size_t close_range_events{0};    ///< LiDAR scans entering a min-range < close_range_m episode
    double max_delay_queue{0}, delay_overflow{0};
    double sensor_stability{kNaN};        ///< 1 - fraction of samples that fell in sudden/stuck/bias anomalies (estimate)
};

struct GeometryReport {
    bool present{false};
    std::string name, hash, unit;
    std::int64_t triangles{0};
    std::uint64_t messages{0};
};

struct RecordingQuality {
    bool analysed{false};
    std::string state;                    ///< finalized | recovered
    std::uint64_t messages_expected{0}, messages_read{0}, read_errors{0};
    std::uint64_t dropped_by_recorder{0};
    std::size_t recorder_gaps{0};
    double duration_s{0};
    std::uint64_t file_bytes{0};
    std::size_t topics{0};
    bool truncated{false};                ///< analysis stopped at a limit
    std::string truncation_reason;
};

struct CorrelationPair {
    std::string a, b;  ///< "<device> <channel>"
    double r{0};
    std::size_t n{0};
};

struct Report {
    std::uint64_t messages{0}, invalid_messages{0};
    std::int64_t first_receive_ns{0}, last_receive_ns{0};
    std::vector<ChannelReport> channels;
    std::vector<TopicReport> topics;
    std::vector<DeviceReport> devices;
    std::vector<Anomaly> anomalies;       ///< sorted by (timestamp, device, sensor, category)
    std::map<std::string, std::uint64_t> anomaly_counts;  ///< per category, including episodes beyond max_anomalies
    std::uint64_t anomalies_dropped{0};
    std::vector<CorrelationPair> correlations;
    GeometryReport geometry;
    RecordingQuality recording;
    bool channels_truncated{false};
};

class Analyzer {
public:
    explicit Analyzer(Config config = {});
    ~Analyzer();
    Analyzer(Analyzer&&) noexcept;
    Analyzer& operator=(Analyzer&&) noexcept;

    /// Folds one message in. Never throws; malformed messages are counted and skipped.
    void feed(const robotics::Message& message);
    /// The analysis so far. Repeatable and side-effect free: calling it twice gives identical results.
    [[nodiscard]] Report report() const;
    /// Pearson correlation of two channels ("<device>|<topic>|<name>" keys are listed in the report) after nearest-time alignment.
    [[nodiscard]] std::optional<CorrelationPair> correlate(const std::string& device_a, const std::string& channel_a, const std::string& device_b,
                                                           const std::string& channel_b, double tolerance_s = 0.1) const;
    [[nodiscard]] const Config& config() const noexcept;
    /// Adds recording-level facts to later reports.
    void set_recording_quality(RecordingQuality q);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// The report as JSON. `mode` is "live" or "recording"; `id` names the source (recording id, or the tenant for live).
[[nodiscard]] std::string to_json(const Report& report, std::string_view mode, std::string_view id);

}  // namespace blackbox::analysis
