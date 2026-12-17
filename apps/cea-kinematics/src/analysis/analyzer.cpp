#include "blackbox/analysis/analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <tuple>

namespace blackbox::analysis {

const char* to_string(Severity s) noexcept {
    switch (s) {
        case Severity::info: return "info";
        case Severity::warning: return "warning";
        case Severity::critical: return "critical";
    }
    return "info";
}

namespace {

using robotics::Message;

constexpr unsigned kRobust = 1, kBias = 2, kStuck = 4, kSatAccel = 8, kSatGyro = 16, kLidarZ = 32;

std::optional<double> num(const adapters::Record& f, std::string_view key) {
    const auto it = f.find(key);
    if (it == f.end()) return std::nullopt;
    if (const auto* d = std::get_if<double>(&it->second)) return *d;
    if (const auto* i = std::get_if<std::int64_t>(&it->second)) return static_cast<double>(*i);
    return std::nullopt;
}
std::string text(const adapters::Record& f, std::string_view key) {
    const auto it = f.find(key);
    if (it == f.end()) return {};
    if (const auto* s = std::get_if<std::string>(&it->second)) return *s;
    return {};
}

template <class T>
void push_bounded(std::vector<T>& v, T value, std::size_t cap, bool rolling, bool* truncated) {
    if (v.size() < cap) {
        v.push_back(std::move(value));
        return;
    }
    if (rolling) {  // drop the oldest quarter at once: amortised O(1) per sample
        v.erase(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(std::max<std::size_t>(cap / 4, 1)));
        v.push_back(std::move(value));
    } else if (truncated != nullptr) {
        *truncated = true;
    }
}

struct Channel {
    std::string device, topic, name;
    unsigned roles{0};
    std::vector<double> t, v;  // seconds (device timestamp), value
    bool truncated{false};
    std::uint64_t seen{0}, flagged{0}, invalid{0};
    std::deque<double> win;
    double last{0};
    bool has_last{false};
    std::size_t run{0};
};

struct TopicState {
    std::string device, schema;
    std::uint64_t count{0}, lost{0}, reordered{0};
    std::size_t missing_ts{0};
    std::vector<std::int64_t> recv;
    std::vector<double> lat_ms;
    std::uint64_t last_seq{0};
    bool seen_seq{false};
    std::int64_t last_recv{0};
    std::deque<double> dts;
    bool recv_truncated{false}, lat_truncated{false};
    // gps
    bool has_ref{false};
    double lat0{0}, lon0{0}, last_e{0}, last_n{0};
    // lidar
    std::deque<double> lidar_counts;
};

struct DeviceState {
    std::int64_t first_recv{0}, last_recv{0};
    // status
    bool has_status{false};
    std::int64_t prev_status_recv{0};
    std::string prev_health;
    bool prev_running{false};
    std::size_t status_messages{0};
    double total_s{0}, up_s{0};
    bool in_fault{false};
    double fault_start_s{0};
    std::vector<FaultEvent> faults;
    std::int64_t restarts_first{-1}, restarts_last{0}, collisions_first{-1}, collisions_last{0};
    double max_delay_queue{0}, delay_overflow{0};
    bool close{false};
    std::size_t close_events{0};
};

}  // namespace

struct Analyzer::Impl {
    Config cfg;
    std::map<std::string, Channel> channels;
    std::map<std::string, TopicState> topics;
    std::map<std::string, DeviceState> devices;
    std::vector<Anomaly> anomalies;
    std::map<std::string, std::size_t> open;           // episode key -> anomaly index
    std::map<std::string, std::uint64_t> last_idx;     // episode key -> sample index of its latest sample
    std::map<std::string, std::uint64_t> counts;
    std::uint64_t dropped{0}, messages{0}, invalid{0};
    std::int64_t first_recv{0}, last_recv{0};
    bool channels_truncated{false}, topics_truncated{false};
    GeometryReport geometry;
    RecordingQuality recording;

    explicit Impl(Config c) : cfg(std::move(c)) {}

    void emit(Anomaly a, std::uint64_t idx, Channel* ch = nullptr) {
        const std::string key = a.device + "|" + a.sensor + "|" + a.category;
        if (ch != nullptr) ++ch->flagged;
        const auto o = open.find(key);
        if (o != open.end() && last_idx[key] + 1 == idx && o->second < anomalies.size()) {  // same episode: extend
            Anomaly& e = anomalies[o->second];
            ++e.samples;
            last_idx[key] = idx;
            if (static_cast<int>(a.severity) > static_cast<int>(e.severity)) e.severity = a.severity;
            return;
        }
        ++counts[a.category];
        last_idx[key] = idx;
        if (anomalies.size() >= cfg.max_anomalies) {
            ++dropped;
            open.erase(key);
            return;
        }
        open[key] = anomalies.size();
        anomalies.push_back(std::move(a));
    }

    Channel* channel(const Message& m, const std::string& name, unsigned roles) {
        const std::string key = m.device_id + "|" + m.topic + "|" + name;
        auto it = channels.find(key);
        if (it == channels.end()) {
            if (channels.size() >= cfg.max_channels) {
                channels_truncated = true;
                return nullptr;
            }
            Channel c;
            c.device = m.device_id;
            c.topic = m.topic;
            c.name = name;
            c.roles = roles;
            it = channels.emplace(key, std::move(c)).first;
        }
        return &it->second;
    }

    static std::string fmt(double x) {
        char b[48];
        std::snprintf(b, sizeof b, "%.4g", x);
        return b;
    }

    void observe(Channel& c, std::int64_t ts_ns, double t_s, double v) {
        if (!std::isfinite(v)) {
            ++c.invalid;
            return;
        }
        if (c.t.size() < cfg.max_samples_per_channel) {
            c.t.push_back(t_s);
            c.v.push_back(v);
        } else if (cfg.rolling) {  // drop the oldest quarter at once: amortised O(1) per sample
            const auto drop = static_cast<std::ptrdiff_t>(std::max<std::size_t>(cfg.max_samples_per_channel / 4, 1));
            c.t.erase(c.t.begin(), c.t.begin() + drop);
            c.v.erase(c.v.begin(), c.v.begin() + drop);
            c.t.push_back(t_s);
            c.v.push_back(v);
        } else {
            c.truncated = true;
        }
        const std::uint64_t idx = c.seen++;
        if ((c.roles & kRobust) != 0 && c.win.size() >= cfg.min_history) {
            std::vector<double> w(c.win.begin(), c.win.end());
            const double med = median_of(w);
            const double mad = mad_of(std::move(w), med);
            const double sigma = std::max({1.4826 * mad, cfg.min_sigma_abs, 1e-3 * std::fabs(med)});
            const double z = std::fabs(v - med) / sigma;
            const double thr = (c.roles & kLidarZ) != 0 ? cfg.lidar_z_threshold : cfg.z_threshold;
            if (z > thr) {
                Anomaly a;
                a.device = c.device;
                a.topic = c.topic;
                a.sensor = c.name;
                a.timestamp_ns = ts_ns;
                a.category = (c.roles & kLidarZ) != 0 ? "lidar_distribution" : "sudden_deviation";
                a.severity = z > 2 * thr ? Severity::critical : Severity::warning;
                a.measured = v;
                a.expected_lo = med - thr * sigma;
                a.expected_hi = med + thr * sigma;
                a.explanation = c.name + " = " + fmt(v) + " is " + fmt(z) + " robust deviations from the recent median " + fmt(med) + " (threshold " + fmt(thr) + ")";
                emit(std::move(a), idx, &c);
            }
        }
        if ((c.roles & kRobust) != 0) {
            c.win.push_back(v);
            if (c.win.size() > cfg.window) c.win.pop_front();
        }
        if ((c.roles & kStuck) != 0) {
            c.run = (c.has_last && v == c.last) ? c.run + 1 : 1;
            c.last = v;
            c.has_last = true;
            if (c.run >= cfg.stuck_run) {
                Anomaly a;
                a.device = c.device;
                a.topic = c.topic;
                a.sensor = c.name;
                a.timestamp_ns = ts_ns;
                a.category = c.name.rfind("imu.", 0) == 0 ? "imu_stuck" : "sensor_stuck";
                a.severity = Severity::warning;
                a.measured = v;
                a.explanation = c.name + " repeated the identical value " + fmt(v) + " for " + std::to_string(c.run) + " consecutive samples (limit " + std::to_string(cfg.stuck_run) + ")";
                emit(std::move(a), idx, &c);
            }
        }
        const double limit = (c.roles & kSatAccel) != 0 ? cfg.accel_limit : (c.roles & kSatGyro) != 0 ? cfg.gyro_limit : 0.0;
        if (limit > 0 && std::fabs(v) >= limit) {
            Anomaly a;
            a.device = c.device;
            a.topic = c.topic;
            a.sensor = c.name;
            a.timestamp_ns = ts_ns;
            a.category = "imu_saturation";
            a.severity = Severity::critical;
            a.measured = v;
            a.expected_lo = -limit;
            a.expected_hi = limit;
            a.explanation = c.name + " = " + fmt(v) + " reached the configured measurement limit +/-" + fmt(limit);
            emit(std::move(a), idx, &c);
        }
    }

    TopicState* topic_state(const Message& m) {
        auto it = topics.find(m.topic);
        if (it == topics.end()) {
            if (topics.size() >= cfg.max_topics) {
                topics_truncated = true;
                return nullptr;
            }
            it = topics.emplace(m.topic, TopicState{}).first;
            it->second.device = m.device_id;
            it->second.schema = m.schema;
        }
        return &it->second;
    }

    void telemetry(const Message& m, TopicState& ts, std::int64_t ts_ns) {
        ++ts.count;
        push_bounded(ts.recv, m.receive_ns, cfg.max_samples_per_channel, cfg.rolling, &ts.recv_truncated);
        // sequence continuity
        if (m.sequence > 0) {
            if (ts.seen_seq && m.sequence > ts.last_seq + 1) {
                const std::uint64_t gap = m.sequence - ts.last_seq - 1;
                ts.lost += gap;
                Anomaly a;
                a.device = m.device_id;
                a.topic = m.topic;
                a.sensor = "sequence";
                a.timestamp_ns = ts_ns;
                a.category = "message_loss";
                a.severity = gap >= 10 ? Severity::critical : Severity::warning;
                a.measured = static_cast<double>(gap);
                a.expected_lo = 0;
                a.expected_hi = 0;
                a.explanation = std::to_string(gap) + " message(s) missing between sequence " + std::to_string(ts.last_seq) + " and " + std::to_string(m.sequence);
                emit(std::move(a), ts.count, nullptr);
            } else if (ts.seen_seq && m.sequence <= ts.last_seq) {
                ++ts.reordered;
            }
            if (!ts.seen_seq || m.sequence > ts.last_seq) ts.last_seq = m.sequence;
            ts.seen_seq = true;
        }
        // latency
        if (m.timestamp_ns > 0 && m.receive_ns > 0) {
            const double lat = static_cast<double>(m.receive_ns - m.timestamp_ns) / 1e6;
            push_bounded(ts.lat_ms, lat, cfg.max_samples_per_channel, cfg.rolling, &ts.lat_truncated);
            if (lat > cfg.latency_ms) {
                Anomaly a;
                a.device = m.device_id;
                a.topic = m.topic;
                a.sensor = "latency";
                a.timestamp_ns = ts_ns;
                a.category = "abnormal_latency";
                a.severity = lat > 4 * cfg.latency_ms ? Severity::critical : Severity::warning;
                a.measured = lat;
                a.expected_hi = cfg.latency_ms;
                a.explanation = "receive - device timestamp = " + fmt(lat) + " ms exceeds " + fmt(cfg.latency_ms) + " ms";
                emit(std::move(a), ts.count, nullptr);
            }
        } else {
            ++ts.missing_ts;
        }
        // arrival gaps
        if (m.receive_ns > 0 && ts.last_recv > 0 && m.receive_ns >= ts.last_recv) {
            const double dt = static_cast<double>(m.receive_ns - ts.last_recv) / 1e9;
            if (ts.dts.size() >= 10) {
                std::vector<double> w(ts.dts.begin(), ts.dts.end());
                const double thr = std::max(cfg.gap_factor * median_of(std::move(w)), cfg.min_gap_s);
                if (dt > thr) {
                    Anomaly a;
                    a.device = m.device_id;
                    a.topic = m.topic;
                    a.sensor = "arrival";
                    a.timestamp_ns = m.receive_ns;
                    a.category = "telemetry_gap";
                    a.severity = dt > 3 * thr ? Severity::critical : Severity::warning;
                    a.measured = dt;
                    a.expected_hi = thr;
                    a.explanation = "no message for " + fmt(dt) + " s on " + m.topic + " (normally every " + fmt(median_of(std::vector<double>(ts.dts.begin(), ts.dts.end()))) + " s)";
                    emit(std::move(a), ts.count, nullptr);
                }
            }
            ts.dts.push_back(dt);
            if (ts.dts.size() > 50) ts.dts.pop_front();
        }
        if (m.receive_ns > 0) ts.last_recv = m.receive_ns;
    }

    void imu(const Message& m, std::int64_t ts_ns, double t_s) {
        static constexpr const char* kAcc[] = {"ax", "ay", "az"};
        static constexpr const char* kGyr[] = {"gx", "gy", "gz"};
        for (int k = 0; k < 6; ++k) {
            const char* key = k < 3 ? kAcc[k] : kGyr[k - 3];
            const auto v = num(m.fields, key);
            if (!v) continue;
            if (Channel* c = channel(m, std::string("imu.") + key, kRobust | kBias | kStuck | (k < 3 ? kSatAccel : kSatGyro))) observe(*c, ts_ns, t_s, *v);
        }
    }

    void gps(const Message& m, TopicState& ts, std::int64_t ts_ns, double t_s) {
        const auto lat = num(m.fields, "latitude_deg"), lon = num(m.fields, "longitude_deg"), alt = num(m.fields, "altitude_m");
        const auto hdop = num(m.fields, "hdop"), sats = num(m.fields, "satellites"), fix = num(m.fields, "fix_type");
        auto sample = [&](const char* name, const std::optional<double>& v, unsigned roles) -> Channel* {
            if (!v) return nullptr;
            Channel* c = channel(m, name, roles);
            if (c != nullptr) observe(*c, ts_ns, t_s, *v);
            return c;
        };
        Channel* ch_h = sample("gps.hdop", hdop, 0);
        Channel* ch_s = sample("gps.satellites", sats, 0);
        Channel* ch_f = sample("gps.fix_type", fix, 0);
        sample("gps.alt_m", alt, kRobust);
        auto degrade = [&](const char* sensor, Channel* c, double measured, double lo, double hi, Severity sev, std::string why) {
            Anomaly a;
            a.device = m.device_id;
            a.topic = m.topic;
            a.sensor = sensor;
            a.timestamp_ns = ts_ns;
            a.category = "gps_degradation";
            a.severity = sev;
            a.measured = measured;
            a.expected_lo = lo;
            a.expected_hi = hi;
            a.explanation = std::move(why);
            emit(std::move(a), c != nullptr ? c->seen : ts.count, c);
        };
        if (fix && *fix < 1) degrade("gps.fix_type", ch_f, *fix, 1, kNaN, Severity::critical, "no GPS fix (fix_type " + fmt(*fix) + ")");
        if (hdop && *hdop > cfg.hdop_max)
            degrade("gps.hdop", ch_h, *hdop, kNaN, cfg.hdop_max, *hdop > 2 * cfg.hdop_max ? Severity::critical : Severity::warning,
                    "HDOP " + fmt(*hdop) + " exceeds " + fmt(cfg.hdop_max));
        if (sats && *sats < static_cast<double>(cfg.satellites_min))
            degrade("gps.satellites", ch_s, *sats, static_cast<double>(cfg.satellites_min), kNaN, Severity::warning,
                    "only " + fmt(*sats) + " satellites (minimum " + std::to_string(cfg.satellites_min) + ")");
        if (lat && lon && std::isfinite(*lat) && std::isfinite(*lon) && (!fix || *fix >= 1)) {
            if (!ts.has_ref) {
                ts.has_ref = true;
                ts.lat0 = *lat;
                ts.lon0 = *lon;
                ts.last_e = ts.last_n = 0;
            } else {
                constexpr double kDegLat = 110540.0, kDegLon = 111320.0;
                const double e = (*lon - ts.lon0) * kDegLon * std::cos(ts.lat0 * 3.14159265358979323846 / 180.0);
                const double n = (*lat - ts.lat0) * kDegLat;
                const double jump = std::hypot(e - ts.last_e, n - ts.last_n);
                ts.last_e = e;
                ts.last_n = n;
                if (Channel* ce = channel(m, "gps.east_m", 0)) observe(*ce, ts_ns, t_s, e);
                if (Channel* cn = channel(m, "gps.north_m", 0)) observe(*cn, ts_ns, t_s, n);
                if (jump > cfg.gps_jump_m) {
                    Anomaly a;
                    a.device = m.device_id;
                    a.topic = m.topic;
                    a.sensor = "gps.position";
                    a.timestamp_ns = ts_ns;
                    a.category = "gps_jump";
                    a.severity = jump > 4 * cfg.gps_jump_m ? Severity::critical : Severity::warning;
                    a.measured = jump;
                    a.expected_hi = cfg.gps_jump_m;
                    a.explanation = "position moved " + fmt(jump) + " m between consecutive fixes (limit " + fmt(cfg.gps_jump_m) + " m)";
                    emit(std::move(a), ts.count, nullptr);
                }
            }
        }
    }

    void cloud(const Message& m, TopicState& ts, DeviceState& dev, std::int64_t ts_ns, double t_s) {
        const auto count = num(m.fields, "point_count"), stride = num(m.fields, "point_stride");
        if (!count || !stride || !m.blob || *stride < 12) return;
        const auto n = static_cast<std::size_t>(*count);
        const auto st = static_cast<std::size_t>(*stride);
        if (m.blob->size() < n * st) return;
        double sum = 0, mn = std::numeric_limits<double>::infinity();
        std::size_t used = 0;
        const std::byte* p = m.blob->data();
        for (std::size_t i = 0; i < n; ++i) {
            float xyz[3];
            std::memcpy(xyz, p + i * st, sizeof xyz);
            if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
            const double x = static_cast<double>(xyz[0]), y = static_cast<double>(xyz[1]), z = static_cast<double>(xyz[2]);
            const double r = std::sqrt(x * x + y * y + z * z);
            if (r <= 0) continue;
            sum += r;
            mn = std::min(mn, r);
            ++used;
        }
        Channel* cp = channel(m, "lidar.points", 0);
        if (cp != nullptr) observe(*cp, ts_ns, t_s, static_cast<double>(used));
        if (used > 0) {
            if (Channel* cm = channel(m, "lidar.mean_range", kRobust | kLidarZ)) observe(*cm, ts_ns, t_s, sum / static_cast<double>(used));
            if (Channel* cn = channel(m, "lidar.min_range", 0)) observe(*cn, ts_ns, t_s, mn);
            const bool close = mn < cfg.close_range_m;
            if (close && !dev.close) ++dev.close_events;
            dev.close = close;
        }
        // dropout: far fewer returns than the recent median
        if (ts.lidar_counts.size() >= std::min<std::size_t>(cfg.lidar_window, 5)) {
            const double med = median_of(std::vector<double>(ts.lidar_counts.begin(), ts.lidar_counts.end()));
            const auto cur = static_cast<double>(used);
            if (med > 0 && cur < cfg.lidar_dropout_fraction * med) {
                Anomaly a;
                a.device = m.device_id;
                a.topic = m.topic;
                a.sensor = "lidar.points";
                a.timestamp_ns = ts_ns;
                a.category = "lidar_dropout";
                a.severity = used == 0 ? Severity::critical : Severity::warning;
                a.measured = cur;
                a.expected_lo = cfg.lidar_dropout_fraction * med;
                a.explanation = "scan has " + fmt(cur) + " valid returns, the recent median is " + fmt(med);
                emit(std::move(a), cp != nullptr ? cp->seen : ts.count, cp);
            }
        }
        ts.lidar_counts.push_back(static_cast<double>(used));
        if (ts.lidar_counts.size() > cfg.lidar_window) ts.lidar_counts.pop_front();
    }

    void status(const Message& m, DeviceState& dev, std::int64_t ts_ns) {
        const std::string health = text(m.fields, "health");
        const bool running = num(m.fields, "running").value_or(0) != 0;
        const std::int64_t r = m.receive_ns > 0 ? m.receive_ns : ts_ns;
        ++dev.status_messages;
        if (dev.has_status && r >= dev.prev_status_recv) {  // attribute the elapsed interval to the previous state
            const double dt = static_cast<double>(r - dev.prev_status_recv) / 1e9;
            dev.total_s += dt;
            if (dev.prev_health == "ok" && dev.prev_running) dev.up_s += dt;
        }
        const double since = dev.first_recv > 0 ? static_cast<double>(r - dev.first_recv) / 1e9 : 0.0;
        const auto fa = num(m.fields, "faults_active_count");
        if (fa) {
            if (*fa > 0 && !dev.in_fault) {
                dev.in_fault = true;
                dev.fault_start_s = since;
                dev.faults.push_back({since, -1, 0});
            } else if (*fa <= 0 && dev.in_fault) {
                dev.in_fault = false;
                dev.faults.back().end_s = since;
                dev.faults.back().duration_s = since - dev.faults.back().start_s;
            }
        }
        if (const auto rs = num(m.fields, "restarts")) {
            const auto v = static_cast<std::int64_t>(*rs);
            if (dev.restarts_first < 0) dev.restarts_first = v;
            if (dev.has_status && v > dev.restarts_last) {
                Anomaly a;
                a.device = m.device_id;
                a.topic = m.topic;
                a.sensor = "status";
                a.timestamp_ns = ts_ns;
                a.category = "device_restart";
                a.severity = Severity::info;
                a.measured = static_cast<double>(v);
                a.expected_hi = static_cast<double>(dev.restarts_last);
                a.explanation = "restart counter rose from " + std::to_string(dev.restarts_last) + " to " + std::to_string(v);
                emit(std::move(a), dev.status_messages, nullptr);
            }
            dev.restarts_last = v;
        }
        if (const auto c = num(m.fields, "collisions")) {
            const auto v = static_cast<std::int64_t>(*c);
            if (dev.collisions_first < 0) dev.collisions_first = v;
            dev.collisions_last = v;
        }
        if (const auto q = num(m.fields, "delay_queue")) dev.max_delay_queue = std::max(dev.max_delay_queue, *q);
        if (const auto o = num(m.fields, "delay_overflow")) dev.delay_overflow = std::max(dev.delay_overflow, *o);
        if (!health.empty() && health != "ok" && health != "unknown" && (!dev.has_status || dev.prev_health != health)) {
            Anomaly a;
            a.device = m.device_id;
            a.topic = m.topic;
            a.sensor = "status";
            a.timestamp_ns = ts_ns;
            a.category = "device_health";
            a.severity = health == "error" ? Severity::critical : Severity::warning;
            a.measured = health == "error" ? 2.0 : 1.0;
            a.expected_hi = 0.0;
            a.explanation = "health is '" + health + "'" + (text(m.fields, "health_message").empty() ? "" : ": " + text(m.fields, "health_message"));
            emit(std::move(a), dev.status_messages, nullptr);
        }
        dev.prev_health = health;
        dev.prev_running = running;
        dev.prev_status_recv = r;
        dev.has_status = true;
    }
};

Analyzer::Analyzer(Config config) : impl_(std::make_unique<Impl>(std::move(config))) {}
Analyzer::~Analyzer() = default;
Analyzer::Analyzer(Analyzer&&) noexcept = default;
Analyzer& Analyzer::operator=(Analyzer&&) noexcept = default;
const Config& Analyzer::config() const noexcept { return impl_->cfg; }
void Analyzer::set_recording_quality(RecordingQuality q) { impl_->recording = std::move(q); }

void Analyzer::feed(const Message& m) {
    Impl& s = *impl_;
    try {
        ++s.messages;
        if (m.topic.empty() || m.device_id.empty()) {
            ++s.invalid;
            return;
        }
        const std::int64_t ts_ns = m.timestamp_ns > 0 ? m.timestamp_ns : m.receive_ns;
        const double t_s = static_cast<double>(ts_ns) / 1e9;
        if (m.receive_ns > 0) {
            if (s.first_recv == 0 || m.receive_ns < s.first_recv) s.first_recv = m.receive_ns;
            s.last_recv = std::max(s.last_recv, m.receive_ns);
        }
        TopicState* ts = s.topic_state(m);
        if (ts == nullptr) return;
        DeviceState& dev = s.devices[m.device_id];
        if (m.receive_ns > 0) {
            if (dev.first_recv == 0) dev.first_recv = m.receive_ns;
            dev.last_recv = std::max(dev.last_recv, m.receive_ns);
        }
        if (m.schema == "TriangleMesh") {
            s.geometry.present = true;
            ++s.geometry.messages;
            s.geometry.name = text(m.fields, "name");
            s.geometry.hash = text(m.fields, "content_hash");
            s.geometry.unit = text(m.fields, "unit");
            s.geometry.triangles = static_cast<std::int64_t>(num(m.fields, "triangle_count").value_or(0));
            ++ts->count;
            return;
        }
        s.telemetry(m, *ts, ts_ns);
        if (m.schema == "Imu") {
            s.imu(m, ts_ns, t_s);
        } else if (m.schema == "GpsFix") {
            s.gps(m, *ts, ts_ns, t_s);
        } else if (m.schema == "Scalar") {
            if (const auto v = num(m.fields, "value"))
                if (Channel* c = s.channel(m, "value", kRobust | kBias | kStuck)) s.observe(*c, ts_ns, t_s, *v);
        } else if (m.schema == "PointCloud") {
            s.cloud(m, *ts, dev, ts_ns, t_s);
        } else if (m.schema == "Generic" && m.fields.contains("health")) {
            s.status(m, dev, ts_ns);
        }
    } catch (...) {  // analysis must never take the caller down
        ++s.invalid;
    }
}

namespace {

std::vector<double> spark_of(const std::vector<double>& v) {
    std::vector<double> out;
    if (v.empty()) return out;
    const std::size_t buckets = std::min<std::size_t>(64, v.size());
    for (std::size_t b = 0; b < buckets; ++b) {
        const std::size_t lo = b * v.size() / buckets, hi = (b + 1) * v.size() / buckets;
        double sum = 0;
        std::size_t n = 0;
        for (std::size_t i = lo; i < hi; ++i)
            if (std::isfinite(v[i])) {
                sum += v[i];
                ++n;
            }
        out.push_back(n > 0 ? sum / static_cast<double>(n) : kNaN);
    }
    return out;
}

std::vector<double> stride_pick(const std::vector<double>& v, std::size_t cap) {
    if (v.size() <= cap) return v;
    std::vector<double> o;
    o.reserve(cap);
    for (std::size_t i = 0; i < cap; ++i) o.push_back(v[i * v.size() / cap]);
    return o;
}

}  // namespace

Report Analyzer::report() const {
    const Impl& s = *impl_;
    Report r;
    r.messages = s.messages;
    r.invalid_messages = s.invalid;
    r.first_receive_ns = s.first_recv;
    r.last_receive_ns = s.last_recv;
    r.geometry = s.geometry;
    r.recording = s.recording;
    r.anomalies = s.anomalies;
    r.anomaly_counts = s.counts;
    r.anomalies_dropped = s.dropped;
    r.channels_truncated = s.channels_truncated || s.topics_truncated;
    const Config& cfg = s.cfg;

    std::map<std::string, std::pair<std::uint64_t, std::uint64_t>> stability;  // device -> (flagged, seen)
    for (const auto& [key, c] : s.channels) {
        ChannelReport cr;
        cr.device = c.device;
        cr.topic = c.topic;
        cr.name = c.name;
        cr.summary = summarize(c.v);
        cr.summary.invalid += c.invalid;
        cr.truncated = c.truncated;
        if (!c.t.empty()) cr.duration_s = c.t.back() - c.t.front();
        if (c.v.size() >= 10) {
            cr.trend = linear_fit(c.t, c.v);
            // Drift only means something for a quantity that should be constant: a vehicle's own position is motion, not drift.
            const bool is_position = c.name == "gps.east_m" || c.name == "gps.north_m";
            if (cr.trend && !is_position) cr.drift_per_hour_estimate = cr.trend->slope * 3600.0;
        }
        cr.spark = spark_of(c.v);
        r.channels.push_back(std::move(cr));
        if (c.roles != 0) {
            auto& st = stability[c.device];
            st.first += c.flagged;
            st.second += c.seen;
        }
        // persistent bias: mean of the newest window against the oldest, on the stored samples
        if ((c.roles & kBias) != 0 && !c.truncated && c.v.size() >= 2 * cfg.bias_window) {
            const std::size_t b = cfg.bias_window;
            const Summary base = summarize(std::span<const double>(c.v.data(), b));
            const Summary recent = summarize(std::span<const double>(c.v.data() + (c.v.size() - b), b));
            const double sigma = std::max(std::isfinite(base.stddev) ? base.stddev : 0.0, cfg.min_sigma_abs);
            const double se = sigma * std::sqrt(2.0 / static_cast<double>(b));
            const double shift = std::fabs(recent.mean - base.mean);
            if (shift > cfg.bias_k * se && shift >= cfg.bias_min_sigmas * sigma) {
                Anomaly a;
                a.device = c.device;
                a.topic = c.topic;
                a.sensor = c.name;
                a.timestamp_ns = static_cast<std::int64_t>(c.t.back() * 1e9);
                a.category = "persistent_bias";
                a.severity = shift > 2 * cfg.bias_min_sigmas * sigma ? Severity::critical : Severity::warning;
                a.measured = recent.mean;
                a.expected_lo = base.mean - cfg.bias_min_sigmas * sigma;
                a.expected_hi = base.mean + cfg.bias_min_sigmas * sigma;
                a.samples = b;
                a.explanation = "mean of the last " + std::to_string(b) + " samples (" + Impl::fmt(recent.mean) + ") moved " + Impl::fmt(shift) + " from the first " + std::to_string(b) +
                                " (" + Impl::fmt(base.mean) + "); baseline sigma " + Impl::fmt(sigma);
                ++r.anomaly_counts["persistent_bias"];
                r.anomalies.push_back(std::move(a));
            }
        }
    }
    std::stable_sort(r.anomalies.begin(), r.anomalies.end(), [](const Anomaly& x, const Anomaly& y) {
        return std::tie(x.timestamp_ns, x.device, x.sensor, x.category) < std::tie(y.timestamp_ns, y.device, y.sensor, y.category);
    });

    for (const auto& [name, t] : s.topics) {
        TopicReport tr;
        tr.topic = name;
        tr.device = t.device;
        tr.schema = t.schema;
        tr.count = t.count;
        tr.arrival = rate_stats(t.recv);
        tr.latency_ms = summarize(t.lat_ms);
        tr.sequence_lost = t.lost;
        tr.sequence_reordered = t.reordered;
        tr.missing_timestamps = t.missing_ts;
        if (t.seen_seq) tr.delivery_ratio = static_cast<double>(t.count) / static_cast<double>(t.count + t.lost);
        if (tr.arrival.median_dt_ms > 0 && tr.arrival.duration_s > 0) {
            const double expected = std::floor(tr.arrival.duration_s * 1000.0 / tr.arrival.median_dt_ms) + 1.0;
            tr.delivery_ratio_estimate = std::min(1.0, static_cast<double>(t.count) / expected);
        }
        r.topics.push_back(std::move(tr));
    }

    for (const auto& [id, d] : s.devices) {
        DeviceReport dr;
        dr.id = id;
        dr.status_messages = d.status_messages;
        dr.observed_s = d.first_recv > 0 ? static_cast<double>(d.last_recv - d.first_recv) / 1e9 : 0.0;
        dr.uptime_s = d.up_s;
        if (d.total_s > 0) dr.availability = d.up_s / d.total_s;
        dr.faults = d.faults;
        std::vector<double> rec;
        for (const FaultEvent& f : d.faults)
            if (f.end_s >= 0) rec.push_back(f.duration_s);
        if (!rec.empty()) {
            const Summary rs = summarize(rec);
            dr.recovery_mean_s = rs.mean;
            dr.recovery_max_s = rs.max;
        }
        dr.restarts = d.restarts_first >= 0 ? d.restarts_last - d.restarts_first : 0;
        dr.collisions = d.collisions_first >= 0 ? d.collisions_last - d.collisions_first : 0;
        dr.close_range_events = d.close_events;
        dr.max_delay_queue = d.max_delay_queue;
        dr.delay_overflow = d.delay_overflow;
        if (const auto it = stability.find(id); it != stability.end() && it->second.second > 0)
            dr.sensor_stability = 1.0 - static_cast<double>(it->second.first) / static_cast<double>(it->second.second);
        r.devices.push_back(std::move(dr));
    }

    // correlations between channels of one device (nearest-time aligned, bounded work)
    std::vector<const Channel*> cands;
    for (const auto& [key, c] : s.channels)
        if (c.v.size() >= 20 && c.name != "gps.satellites" && c.name != "gps.fix_type") cands.push_back(&c);
    if (cands.size() > 24) cands.resize(24);
    for (std::size_t i = 0; i < cands.size(); ++i)
        for (std::size_t j = i + 1; j < cands.size(); ++j) {
            if (cands[i]->device != cands[j]->device) continue;
            const AlignedPairs ap = align_nearest(stride_pick(cands[i]->t, 4000), stride_pick(cands[i]->v, 4000), stride_pick(cands[j]->t, 4000), stride_pick(cands[j]->v, 4000), 0.1);
            if (ap.a.size() < 20) continue;
            if (const auto rr = correlation(ap.a, ap.b); rr && std::fabs(*rr) >= 0.5)
                r.correlations.push_back({cands[i]->device + " " + cands[i]->name, cands[j]->device + " " + cands[j]->name, *rr, ap.a.size()});
        }
    std::stable_sort(r.correlations.begin(), r.correlations.end(), [](const CorrelationPair& a, const CorrelationPair& b) {
        if (std::fabs(a.r) != std::fabs(b.r)) return std::fabs(a.r) > std::fabs(b.r);
        return std::tie(a.a, a.b) < std::tie(b.a, b.b);
    });
    if (r.correlations.size() > 12) r.correlations.resize(12);
    return r;
}

std::optional<CorrelationPair> Analyzer::correlate(const std::string& da, const std::string& ca, const std::string& db, const std::string& cb, double tol) const {
    const Channel *a = nullptr, *b = nullptr;
    for (const auto& [key, c] : impl_->channels) {
        if (c.device == da && c.name == ca && a == nullptr) a = &c;
        if (c.device == db && c.name == cb && b == nullptr) b = &c;
    }
    if (a == nullptr || b == nullptr) return std::nullopt;
    const AlignedPairs ap = align_nearest(a->t, a->v, b->t, b->v, tol);
    const auto r = correlation(ap.a, ap.b);
    if (!r) return std::nullopt;
    return CorrelationPair{da + " " + ca, db + " " + cb, *r, ap.a.size()};
}

// ---- JSON ---------------------------------------------------------------------------------------------------------------

namespace {

void jstr(std::string& o, std::string_view s) {
    o += '"';
    for (const char ch : s) {
        const auto c = static_cast<unsigned char>(ch);
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (c < 0x20) {
                    char b[8];
                    std::snprintf(b, sizeof b, "\\u%04x", c);
                    o += b;
                } else {
                    o += ch;
                }
        }
    }
    o += '"';
}
void jnum(std::string& o, double x) {
    if (!std::isfinite(x)) {
        o += "null";
        return;
    }
    char b[40];
    std::snprintf(b, sizeof b, "%.10g", x);
    o += b;
}
void jkey(std::string& o, const char* k) {
    o += '"';
    o += k;
    o += "\":";
}
void jsummary(std::string& o, const Summary& s) {
    o += '{';
    jkey(o, "count"); o += std::to_string(s.count); o += ',';
    jkey(o, "invalid"); o += std::to_string(s.invalid); o += ',';
    const std::pair<const char*, double> kv[] = {{"mean", s.mean}, {"stddev", s.stddev}, {"variance", s.variance}, {"min", s.min}, {"p05", s.p05}, {"p25", s.p25},
                                                  {"median", s.median}, {"p75", s.p75}, {"p95", s.p95}, {"p99", s.p99}, {"max", s.max}};
    bool first = true;
    for (const auto& [k, v] : kv) {
        if (!first) o += ',';
        first = false;
        jkey(o, k);
        jnum(o, v);
    }
    o += '}';
}

}  // namespace

std::string to_json(const Report& r, std::string_view mode, std::string_view id) {
    std::string o;
    o.reserve(8192);
    o += '{';
    jkey(o, "version"); o += "1,";
    jkey(o, "mode"); jstr(o, mode); o += ',';
    jkey(o, "source"); jstr(o, id); o += ',';
    jkey(o, "basis"); jstr(o, "Fields ending in _estimate are derived estimates; all other metrics are measured on the analysed messages. Simulated telemetry says nothing about real-world sensor accuracy."); o += ',';
    jkey(o, "messages"); o += std::to_string(r.messages); o += ',';
    jkey(o, "invalid_messages"); o += std::to_string(r.invalid_messages); o += ',';
    jkey(o, "first_receive_ns"); o += std::to_string(r.first_receive_ns); o += ',';
    jkey(o, "last_receive_ns"); o += std::to_string(r.last_receive_ns); o += ',';
    jkey(o, "truncated"); o += r.channels_truncated ? "true," : "false,";

    jkey(o, "channels"); o += '[';
    for (std::size_t i = 0; i < r.channels.size(); ++i) {
        const ChannelReport& c = r.channels[i];
        if (i) o += ',';
        o += '{';
        jkey(o, "device"); jstr(o, c.device); o += ',';
        jkey(o, "topic"); jstr(o, c.topic); o += ',';
        jkey(o, "name"); jstr(o, c.name); o += ',';
        jkey(o, "duration_s"); jnum(o, c.duration_s); o += ',';
        jkey(o, "truncated"); o += c.truncated ? "true," : "false,";
        jkey(o, "summary"); jsummary(o, c.summary); o += ',';
        jkey(o, "trend_slope_per_s"); jnum(o, c.trend ? c.trend->slope : kNaN); o += ',';
        jkey(o, "trend_r2"); jnum(o, c.trend ? c.trend->r2 : kNaN); o += ',';
        jkey(o, "drift_per_hour_estimate"); jnum(o, c.drift_per_hour_estimate); o += ',';
        jkey(o, "spark"); o += '[';
        for (std::size_t k = 0; k < c.spark.size(); ++k) {
            if (k) o += ',';
            jnum(o, c.spark[k]);
        }
        o += "]}";
    }
    o += "],";

    jkey(o, "topics"); o += '[';
    for (std::size_t i = 0; i < r.topics.size(); ++i) {
        const TopicReport& t = r.topics[i];
        if (i) o += ',';
        o += '{';
        jkey(o, "topic"); jstr(o, t.topic); o += ',';
        jkey(o, "device"); jstr(o, t.device); o += ',';
        jkey(o, "schema"); jstr(o, t.schema); o += ',';
        jkey(o, "count"); o += std::to_string(t.count); o += ',';
        jkey(o, "mean_hz"); jnum(o, t.arrival.mean_hz); o += ',';
        jkey(o, "median_dt_ms"); jnum(o, t.arrival.median_dt_ms); o += ',';
        jkey(o, "p95_dt_ms"); jnum(o, t.arrival.p95_dt_ms); o += ',';
        jkey(o, "max_dt_ms"); jnum(o, t.arrival.max_dt_ms); o += ',';
        jkey(o, "jitter_ms"); jnum(o, t.arrival.jitter_ms); o += ',';
        jkey(o, "gaps"); o += std::to_string(t.arrival.gaps); o += ',';
        jkey(o, "gap_total_s"); jnum(o, t.arrival.gap_total_s); o += ',';
        jkey(o, "out_of_order"); o += std::to_string(t.arrival.out_of_order); o += ',';
        jkey(o, "missing_timestamps"); o += std::to_string(t.missing_timestamps); o += ',';
        jkey(o, "latency_ms"); jsummary(o, t.latency_ms); o += ',';
        jkey(o, "sequence_lost"); o += std::to_string(t.sequence_lost); o += ',';
        jkey(o, "sequence_reordered"); o += std::to_string(t.sequence_reordered); o += ',';
        jkey(o, "delivery_ratio"); jnum(o, t.delivery_ratio); o += ',';
        jkey(o, "delivery_ratio_estimate"); jnum(o, t.delivery_ratio_estimate);
        o += '}';
    }
    o += "],";

    jkey(o, "devices"); o += '[';
    for (std::size_t i = 0; i < r.devices.size(); ++i) {
        const DeviceReport& d = r.devices[i];
        if (i) o += ',';
        o += '{';
        jkey(o, "id"); jstr(o, d.id); o += ',';
        jkey(o, "status_messages"); o += std::to_string(d.status_messages); o += ',';
        jkey(o, "observed_s"); jnum(o, d.observed_s); o += ',';
        jkey(o, "uptime_s"); jnum(o, d.uptime_s); o += ',';
        jkey(o, "availability"); jnum(o, d.availability); o += ',';
        jkey(o, "fault_count"); o += std::to_string(d.faults.size()); o += ',';
        jkey(o, "faults"); o += '[';
        for (std::size_t k = 0; k < d.faults.size() && k < 50; ++k) {
            if (k) o += ',';
            o += '{';
            jkey(o, "start_s"); jnum(o, d.faults[k].start_s); o += ',';
            jkey(o, "end_s"); jnum(o, d.faults[k].end_s >= 0 ? d.faults[k].end_s : kNaN); o += ',';
            jkey(o, "duration_s"); jnum(o, d.faults[k].end_s >= 0 ? d.faults[k].duration_s : kNaN);
            o += '}';
        }
        o += "],";
        jkey(o, "recovery_mean_s"); jnum(o, d.recovery_mean_s); o += ',';
        jkey(o, "recovery_max_s"); jnum(o, d.recovery_max_s); o += ',';
        jkey(o, "restarts"); o += std::to_string(d.restarts); o += ',';
        jkey(o, "collisions"); o += std::to_string(d.collisions); o += ',';
        jkey(o, "close_range_events"); o += std::to_string(d.close_range_events); o += ',';
        jkey(o, "max_delay_queue"); jnum(o, d.max_delay_queue); o += ',';
        jkey(o, "delay_overflow"); jnum(o, d.delay_overflow); o += ',';
        jkey(o, "sensor_stability_estimate"); jnum(o, d.sensor_stability);
        o += '}';
    }
    o += "],";

    jkey(o, "anomalies"); o += '[';
    for (std::size_t i = 0; i < r.anomalies.size(); ++i) {
        const Anomaly& a = r.anomalies[i];
        if (i) o += ',';
        o += '{';
        jkey(o, "device"); jstr(o, a.device); o += ',';
        jkey(o, "topic"); jstr(o, a.topic); o += ',';
        jkey(o, "sensor"); jstr(o, a.sensor); o += ',';
        jkey(o, "timestamp_ns"); o += std::to_string(a.timestamp_ns); o += ',';
        jkey(o, "category"); jstr(o, a.category); o += ',';
        jkey(o, "severity"); jstr(o, to_string(a.severity)); o += ',';
        jkey(o, "measured"); jnum(o, a.measured); o += ',';
        jkey(o, "expected_lo"); jnum(o, a.expected_lo); o += ',';
        jkey(o, "expected_hi"); jnum(o, a.expected_hi); o += ',';
        jkey(o, "samples"); o += std::to_string(a.samples); o += ',';
        jkey(o, "explanation"); jstr(o, a.explanation);
        o += '}';
    }
    o += "],";
    jkey(o, "anomaly_counts"); o += '{';
    bool first = true;
    for (const auto& [k, v] : r.anomaly_counts) {
        if (!first) o += ',';
        first = false;
        jstr(o, k);
        o += ':';
        o += std::to_string(v);
    }
    o += "},";
    jkey(o, "anomalies_dropped"); o += std::to_string(r.anomalies_dropped); o += ',';

    jkey(o, "correlations"); o += '[';
    for (std::size_t i = 0; i < r.correlations.size(); ++i) {
        if (i) o += ',';
        o += '{';
        jkey(o, "a"); jstr(o, r.correlations[i].a); o += ',';
        jkey(o, "b"); jstr(o, r.correlations[i].b); o += ',';
        jkey(o, "r"); jnum(o, r.correlations[i].r); o += ',';
        jkey(o, "n"); o += std::to_string(r.correlations[i].n);
        o += '}';
    }
    o += "],";

    jkey(o, "geometry"); o += '{';
    jkey(o, "present"); o += r.geometry.present ? "true," : "false,";
    jkey(o, "name"); jstr(o, r.geometry.name); o += ',';
    jkey(o, "hash"); jstr(o, r.geometry.hash); o += ',';
    jkey(o, "unit"); jstr(o, r.geometry.unit); o += ',';
    jkey(o, "triangles"); o += std::to_string(r.geometry.triangles); o += ',';
    jkey(o, "messages"); o += std::to_string(r.geometry.messages);
    o += "},";

    const RecordingQuality& q = r.recording;
    jkey(o, "recording"); o += '{';
    jkey(o, "analysed"); o += q.analysed ? "true," : "false,";
    jkey(o, "state"); jstr(o, q.state); o += ',';
    jkey(o, "messages_expected"); o += std::to_string(q.messages_expected); o += ',';
    jkey(o, "messages_read"); o += std::to_string(q.messages_read); o += ',';
    jkey(o, "read_errors"); o += std::to_string(q.read_errors); o += ',';
    jkey(o, "dropped_by_recorder"); o += std::to_string(q.dropped_by_recorder); o += ',';
    jkey(o, "recorder_gaps"); o += std::to_string(q.recorder_gaps); o += ',';
    jkey(o, "duration_s"); jnum(o, q.duration_s); o += ',';
    jkey(o, "file_bytes"); o += std::to_string(q.file_bytes); o += ',';
    jkey(o, "topics"); o += std::to_string(q.topics); o += ',';
    jkey(o, "truncated"); o += q.truncated ? "true," : "false,";
    jkey(o, "truncation_reason"); jstr(o, q.truncation_reason);
    o += "}}";
    return o;
}

}  // namespace blackbox::analysis
