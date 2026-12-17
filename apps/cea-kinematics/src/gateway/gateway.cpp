#include "blackbox/gateway/gateway.hpp"

#include "blackbox/robotics/geometry_service.hpp"
#include "blackbox/robotics/sim.hpp"

#include <cstdio>

namespace blackbox::gateway {
namespace {

constexpr std::byte kM0{'G'}, kM1{'W'};
constexpr std::uint8_t kVersion = 1;

void put32(std::vector<std::byte>& o, std::uint32_t v) { for (int s = 24; s >= 0; s -= 8) o.push_back(static_cast<std::byte>(v >> s)); }
void put64(std::vector<std::byte>& o, std::uint64_t v) { for (int s = 56; s >= 0; s -= 8) o.push_back(static_cast<std::byte>(v >> s)); }
void put_str(std::vector<std::byte>& o, const std::string& s) {
    put32(o, static_cast<std::uint32_t>(s.size()));
    const auto* p = reinterpret_cast<const std::byte*>(s.data());
    o.insert(o.end(), p, p + s.size());
}

bool valid_type(std::uint8_t t) { return (t >= 1 && t <= 10) || (t >= 14 && t <= 29); }

void json_string(std::string& out, std::string_view s) {
    out += '"';
    for (const char ch : s) {
        const auto c = static_cast<unsigned char>(ch);
        if (c == '"' || c == '\\') {
            out += '\\';
            out += ch;
        } else if (c < 0x20) {
            char b[8];
            std::snprintf(b, sizeof b, "\\u%04x", static_cast<unsigned>(c));
            out += b;
        } else if (c >= 0x80) {
            out += '?';  // non-ASCII is not carried: the output is valid UTF-8 by construction
        } else {
            out += ch;
        }
    }
    out += '"';
}

std::string number(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}

void json_map(std::string& out, const std::map<std::string, std::string>& m) {
    out += '{';
    bool first = true;
    for (const auto& [k, v] : m) {
        if (!first) out += ',';
        first = false;
        json_string(out, k);
        out += ':';
        json_string(out, v);
    }
    out += '}';
}

std::string devices_json(const std::vector<robotics::DeviceRecord>& devices) {
    std::string o = "[";
    bool first = true;
    for (const auto& r : devices) {
        const auto& d = r.definition;
        if (!first) o += ',';
        first = false;
        o += "{\"id\":";
        json_string(o, d.id);
        o += ",\"type\":";
        json_string(o, robotics::to_string(d.type));
        o += ",\"tenant\":";
        json_string(o, d.tenant);
        o += ",\"name\":";
        json_string(o, d.display_name);
        o += ",\"state\":";
        json_string(o, robotics::to_string(r.state));
        o += ",\"revision\":" + std::to_string(r.revision);
        o += ",\"health\":{\"level\":";
        json_string(o, robotics::to_string(r.health.level));
        o += ",\"message\":";
        json_string(o, r.health.message);
        o += ",\"updated_ns\":" + std::to_string(r.health.updated_ns) + "}";
        o += ",\"metadata\":";
        json_map(o, d.metadata);
        o += ",\"config\":";
        json_map(o, d.config);
        o += ",\"capabilities\":[";
        for (std::size_t i = 0; i < d.capabilities.size(); ++i) {
            const auto& c = d.capabilities[i];
            if (i != 0) o += ',';
            o += "{\"kind\":";
            json_string(o, robotics::to_string(c.kind));
            o += ",\"name\":";
            json_string(o, c.name);
            o += ",\"topic\":";
            json_string(o, robotics::topic_name(d.id, c.name));
            o += ",\"schema\":";
            json_string(o, robotics::schema_for(c.kind));
            o += ",\"frame_id\":";
            json_string(o, c.frame_id);
            o += ",\"rate_hz\":" + number(c.rate_hz) + "}";
        }
        o += "]}";
    }
    return o + "]";
}

std::map<std::string, std::string> parse_args(const std::vector<std::byte>& body) {
    std::map<std::string, std::string> args;
    const std::string_view text(reinterpret_cast<const char*>(body.data()), body.size());
    std::size_t pos = 0;
    while (pos < text.size() && args.size() < 16) {
        std::size_t end = text.find('\n', pos);
        if (end == std::string_view::npos) end = text.size();
        const std::string_view line = text.substr(pos, end - pos);
        const std::size_t eq = line.find('=');
        if (eq != std::string_view::npos && eq > 0 && eq <= 64 && line.size() - eq <= 256)
            args.emplace(std::string(line.substr(0, eq)), std::string(line.substr(eq + 1)));
        pos = end + 1;
    }
    return args;
}

/// Strict form for configuration bodies: every line must be key=value (no silent dropping, no truncation).
bool parse_config(const std::vector<std::byte>& body, std::map<std::string, std::string>& out, std::string& why) {
    const std::string_view text(reinterpret_cast<const char*>(body.data()), body.size());
    std::size_t pos = 0;
    while (pos < text.size()) {
        std::size_t end = text.find('\n', pos);
        if (end == std::string_view::npos) end = text.size();
        const std::string_view line = text.substr(pos, end - pos);
        pos = end + 1;
        if (line.empty()) continue;
        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos || eq == 0 || eq > 64 || line.size() - eq > 1024) {
            why = "malformed configuration line '" + std::string(line.substr(0, 40)) + "' (expected key=value)";
            return false;
        }
        if (out.size() >= 128) {
            why = "too many configuration keys (limit 128)";
            return false;
        }
        if (!out.emplace(std::string(line.substr(0, eq)), std::string(line.substr(eq + 1))).second) {
            why = "duplicate configuration key '" + std::string(line.substr(0, eq)) + "'";
            return false;
        }
    }
    return true;
}

std::string issues_text(const adapters::Issues& issues) {
    std::string out;
    std::size_t n = 0;
    for (const auto& i : issues) {
        if (i.severity != adapters::Severity::error) continue;
        if (n++ == 4) { out += "; ..."; break; }
        out += (out.empty() ? "" : "; ") + adapters::to_string(i);
    }
    return out;
}

Frame reply(FrameType t, std::uint64_t id, std::string text = {}) {
    Frame f;
    f.type = t;
    f.request_id = id;
    f.text = std::move(text);
    return f;
}

}  // namespace

std::vector<std::byte> encode(const Frame& f) {
    std::vector<std::byte> o{kM0, kM1, static_cast<std::byte>(kVersion), static_cast<std::byte>(f.type)};
    put64(o, f.request_id);
    put_str(o, f.topic);
    put_str(o, f.text);
    put32(o, static_cast<std::uint32_t>(f.body.size()));
    o.insert(o.end(), f.body.begin(), f.body.end());
    return o;
}

std::optional<Frame> decode_frame(std::span<const std::byte> in) {
    if (in.size() < 4 + 8 + 4 + 4 + 4 || in.size() > kMaxFrameBytes || in[0] != kM0 || in[1] != kM1 ||
        static_cast<std::uint8_t>(in[2]) != kVersion)
        return std::nullopt;
    const auto type = static_cast<std::uint8_t>(in[3]);
    if (!valid_type(type)) return std::nullopt;
    in = in.subspan(4);
    bool ok = true;
    auto u32 = [&]() -> std::uint32_t {
        if (in.size() < 4) { ok = false; return 0; }
        std::uint32_t v = 0;
        for (std::size_t i = 0; i < 4; ++i) v = (v << 8) | static_cast<std::uint8_t>(in[i]);
        in = in.subspan(4);
        return v;
    };
    Frame f;
    f.type = static_cast<FrameType>(type);
    for (std::size_t i = 0; i < 8; ++i) f.request_id = (f.request_id << 8) | static_cast<std::uint8_t>(in[i]);
    in = in.subspan(8);
    auto str = [&]() -> std::string {
        const std::uint32_t n = u32();
        if (!ok || n > (1u << 20) || in.size() < n) { ok = false; return {}; }
        std::string s(reinterpret_cast<const char*>(in.data()), n);
        in = in.subspan(n);
        return s;
    };
    f.topic = str();
    f.text = str();
    const std::uint32_t bn = u32();
    if (!ok || in.size() != bn) return std::nullopt;
    f.body.assign(in.begin(), in.end());
    return f;
}

robotics::Result<policy::Principal> CredentialAuthenticator::authenticate(std::string_view token) const {
    auto r = authority_.verify(token, clock_ms_());
    if (auto* ec = std::get_if<std::error_code>(&r)) return *ec;
    return std::get<policy::Principal>(std::move(r));
}

Frame Session::analyze(const Frame& req) {
    if (req.text == "live") {
        analysis::LiveAnalysis* live = nullptr;
        {
            const std::lock_guard lock(analysis_mutex_);
            if (!live_) live_ = std::make_unique<analysis::LiveAnalysis>(bus_, principal_);
            live = live_.get();
        }
        try {
            return reply(FrameType::analysis, req.request_id, live->snapshot_json());
        } catch (const std::exception& e) {
            return reply(FrameType::error, req.request_id, std::string("analysis failed: ") + e.what());
        }
    }
    if (req.text == "recording") {
        if (recordings_ == nullptr) return reply(FrameType::error, req.request_id, "recordings unavailable");
        auto opened = recordings_->open(principal_, req.topic);  // policy (recording.read), tenant isolation and audit live here
        if (auto* ec = std::get_if<std::error_code>(&opened)) return reply(FrameType::error, req.request_id, ec->message());
        try {
            auto reader = std::get<std::shared_ptr<recording::RecordingReader>>(std::move(opened));
            analysis::RecordingAnalysisOptions options;
            options.cancel = &closing_;
            return reply(FrameType::analysis, req.request_id, analysis::to_json(analysis::analyze_recording(*reader, options), "recording", req.topic));
        } catch (const std::exception& e) {
            return reply(FrameType::error, req.request_id, std::string("analysis failed: ") + e.what());
        }
    }
    return reply(FrameType::error, req.request_id, "analyze: text must be 'live' or 'recording'");
}

Frame Session::handle(const Frame& req) {
    if (req.type == FrameType::analyze) return analyze(req);
    const std::lock_guard lock(mutex_);
    using robotics::RoboticsErrc;
    if (rec_ && RecordingChannel::handles(req.type)) {
        Frame r = rec_->handle(req);
        if (req.type == FrameType::open_recording || req.type == FrameType::close_recording)
            for (auto& [topic, sub] : subs_) (void)sub->poll();  // live data queued before the switch is stale after it
        return r;
    }
    switch (req.type) {
        case FrameType::subscribe: {
            if (const auto existing = subs_.find(req.topic); existing != subs_.end()) {
                if (!existing->second->closed()) return reply(FrameType::ack, req.request_id);
                subs_.erase(existing);  // closed by a device removal: the topic may have been re-created, so subscribe afresh
            }
            if (subs_.size() >= kMaxSubscriptions) return reply(FrameType::error, req.request_id, "too many subscriptions");
            auto r = bus_.subscribe(principal_, req.topic);
            if (auto* ec = std::get_if<std::error_code>(&r)) return reply(FrameType::error, req.request_id, ec->message());
            subs_[req.topic] = std::get<std::shared_ptr<robotics::Subscription>>(std::move(r));
            return reply(FrameType::ack, req.request_id);
        }
        case FrameType::unsubscribe: {
            const auto it = subs_.find(req.topic);
            if (it == subs_.end()) return reply(FrameType::error, req.request_id, "not subscribed");
            it->second->close();
            subs_.erase(it);
            return reply(FrameType::ack, req.request_id);
        }
        case FrameType::publish: {
            auto m = robotics::decode_message(req.body);
            if (!m) return reply(FrameType::error, req.request_id, "malformed message");
            if (auto ec = bus_.publish(principal_, std::move(*m))) return reply(FrameType::error, req.request_id, ec.message());
            return reply(FrameType::ack, req.request_id);
        }
        case FrameType::list_topics: {
            std::string names;
            for (const auto& t : bus_.topics(principal_)) names += t.name + "\n";
            return reply(FrameType::topics, req.request_id, std::move(names));
        }
        case FrameType::list_devices: {
            if (registry_ == nullptr) return reply(FrameType::error, req.request_id, "devices unavailable");
            return reply(FrameType::devices, req.request_id, devices_json(registry_->list(principal_)));
        }
        case FrameType::command: {
            if (manager_ == nullptr) return reply(FrameType::error, req.request_id, "commands unavailable");
            if (req.text == "restart") {
                if (auto ec = manager_->restart(principal_, req.topic)) return reply(FrameType::error, req.request_id, ec.message());
                return reply(FrameType::ack, req.request_id, "restarted");
            }
            if (req.text == "configure") {
                std::map<std::string, std::string> cfg;
                std::string why;
                if (!parse_config(req.body, cfg, why)) return reply(FrameType::error, req.request_id, why);
                auto r = manager_->configure(principal_, req.topic, std::move(cfg));
                if (auto* ec = std::get_if<std::error_code>(&r)) return reply(FrameType::error, req.request_id, ec->message());
                const auto& issues = std::get<adapters::Issues>(r);
                if (adapters::has_errors(issues)) return reply(FrameType::error, req.request_id, issues_text(issues));
                return reply(FrameType::ack, req.request_id, "configured");
            }
            if (req.text == "reconnect") {
                if (auto ec = manager_->reconnect(principal_, req.topic)) return reply(FrameType::error, req.request_id, ec.message());
                return reply(FrameType::ack, req.request_id, "reconnected");
            }
            auto r = manager_->command(principal_, req.topic, robotics::Command{req.text, parse_args(req.body)});
            if (auto* ec = std::get_if<std::error_code>(&r)) return reply(FrameType::error, req.request_id, ec->message());
            const auto& res = std::get<robotics::CommandResult>(r);
            return reply(res.ok ? FrameType::ack : FrameType::error, req.request_id, res.message);
        }
        case FrameType::create_device: {
            if (manager_ == nullptr || registry_ == nullptr) return reply(FrameType::error, req.request_id, "device creation unavailable");
            robotics::VirtualDeviceSpec spec;
            spec.id = req.topic;
            spec.tenant = principal_.tenant;
            bool known = false;
            for (const auto t : {robotics::DeviceType::rover, robotics::DeviceType::quadcopter, robotics::DeviceType::generic_sensor})
                if (robotics::to_string(t) == req.text) { spec.type = t; known = true; }
            if (!known) return reply(FrameType::error, req.request_id, "unknown device type '" + req.text + "' (rover, quadcopter, generic_sensor)");
            if (registry_->list(principal_).size() >= kMaxDevicesPerTenant) return reply(FrameType::error, req.request_id, "device limit reached");
            std::string why;
            if (!parse_config(req.body, spec.config, why)) return reply(FrameType::error, req.request_id, why);
            if (geometry_ != nullptr) spec.geometry = geometry_->resolver_for(principal_);
            robotics::CreateResult created = robotics::create_virtual_device(spec);
            if (!created.ok()) return reply(FrameType::error, req.request_id, issues_text(created.issues));
            if (auto ec = manager_->attach(principal_, created.device)) return reply(FrameType::error, req.request_id, ec.message());
            return reply(FrameType::ack, req.request_id, "created");
        }
        case FrameType::list_geometry: {
            if (geometry_ == nullptr) return reply(FrameType::error, req.request_id, "geometry unavailable");
            return reply(FrameType::geometry, req.request_id, geometry_->list_json(principal_));
        }
        case FrameType::remove_device: {
            if (manager_ == nullptr) return reply(FrameType::error, req.request_id, "device removal unavailable");
            if (auto ec = manager_->remove(principal_, req.topic)) return reply(FrameType::error, req.request_id, ec.message());
            return reply(FrameType::ack, req.request_id, "removed");
        }
        default: return reply(FrameType::error, req.request_id, "unsupported frame type");
    }
}

void Session::pump_analysis() {
    analysis::LiveAnalysis* live = nullptr;
    {
        const std::lock_guard lock(analysis_mutex_);
        live = live_.get();
    }
    if (live != nullptr) live->pump();
}

std::vector<Frame> Session::drain(std::size_t max) {
    pump_analysis();  // the live analyzer is independent of playback: it only ever sees live data
    const std::lock_guard lock(mutex_);
    std::vector<Frame> out;
    if (rec_ && rec_->in_playback()) {  // isolation: while replaying, the client sees the recording only
        for (auto& [topic, sub] : subs_) (void)sub->poll();
        return rec_->drain(max);
    }
    for (auto& [topic, sub] : subs_) {
        if (out.size() >= max) break;
        for (robotics::Message& m : sub->poll(max - out.size())) {
            Frame f;
            f.type = FrameType::data;
            f.topic = topic;
            f.body = robotics::encode(m);
            out.push_back(std::move(f));
        }
    }
    if (rec_)
        for (Frame& f : rec_->drain(max)) out.push_back(std::move(f));  // live mode: only `state` frames (recording status)
    return out;
}

void Session::tick_playback(std::int64_t dt_ns) {
    const std::lock_guard lock(mutex_);
    if (rec_) rec_->tick(dt_ns);
}

void Session::close() {
    closing_ = true;  // cancels a recording analysis in progress on another thread
    {
        const std::lock_guard lock(analysis_mutex_);
        live_.reset();
    }
    const std::lock_guard lock(mutex_);
    for (auto& [t, s] : subs_) s->close();
    subs_.clear();
}

robotics::Result<std::shared_ptr<Session>> Gateway::open_session(std::string_view token) {
    auto p = auth_.authenticate(token);
    if (auto* ec = std::get_if<std::error_code>(&p)) return *ec;
    const std::lock_guard lock(mutex_);
    auto s = std::make_shared<Session>(next_id_++, std::get<policy::Principal>(std::move(p)), bus_, registry_, manager_, recordings_, geometry_);
    sessions_[s->id()] = s;
    return s;
}

std::pair<Frame, std::shared_ptr<Session>> Gateway::authenticate(const Frame& request) {
    if (request.type != FrameType::auth)
        return {reply(FrameType::error, request.request_id, "authentication required"), nullptr};
    auto r = open_session(request.text);
    if (auto* ec = std::get_if<std::error_code>(&r))
        return {reply(FrameType::error, request.request_id, ec->message()), nullptr};
    return {reply(FrameType::ack, request.request_id), std::get<std::shared_ptr<Session>>(std::move(r))};
}

void Gateway::close_session(std::uint64_t id) {
    std::shared_ptr<Session> s;
    {
        const std::lock_guard lock(mutex_);
        const auto it = sessions_.find(id);
        if (it == sessions_.end()) return;
        s = std::move(it->second);
        sessions_.erase(it);
    }
    s->close();
}

void Gateway::tick(std::int64_t dt_ns) {
    std::vector<std::shared_ptr<Session>> all;
    {
        const std::lock_guard lock(mutex_);
        for (const auto& [id, s] : sessions_) all.push_back(s);
    }
    for (const auto& s : all) s->tick_playback(dt_ns);
}

std::size_t Gateway::session_count() const { const std::lock_guard l(mutex_); return sessions_.size(); }

}  // namespace blackbox::gateway
