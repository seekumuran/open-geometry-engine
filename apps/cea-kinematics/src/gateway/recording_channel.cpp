#include "blackbox/gateway/recording_channel.hpp"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

namespace blackbox::gateway {
namespace {

void js(std::string& o, std::string_view s) {
    o += '"';
    for (const char ch : s) {
        const auto c = static_cast<unsigned char>(ch);
        if (c == '"' || c == '\\') {
            o += '\\';
            o += ch;
        } else if (c < 0x20) {
            char b[8];
            std::snprintf(b, sizeof b, "\\u%04x", static_cast<unsigned>(c));
            o += b;
        } else if (c >= 0x80) {
            o += '?';
        } else {
            o += ch;
        }
    }
    o += '"';
}

std::string ns(std::int64_t v) { return "\"" + std::to_string(v) + "\""; }  // 64-bit times travel as strings (JS numbers are doubles)

std::string session_json(const recording::SessionInfo& s) {
    std::string o = "{\"id\":";
    js(o, s.id);
    o += ",\"label\":";
    js(o, s.label);
    o += ",\"tenant\":";
    js(o, s.tenant);
    o += ",\"created_unix_ms\":" + std::to_string(s.created_unix_ms);
    o += ",\"start_ns\":" + ns(s.start_ns) + ",\"end_ns\":" + ns(s.end_ns);
    o += ",\"message_count\":" + std::to_string(s.message_count) + ",\"dropped\":" + std::to_string(s.dropped);
    o += ",\"file_bytes\":" + std::to_string(s.file_bytes) + ",\"version\":" + std::to_string(s.version);
    o += ",\"state\":";
    js(o, recording::to_string(s.state));
    o += ",\"gaps\":" + std::to_string(s.gaps.size()) + ",\"topics\":[";
    for (std::size_t i = 0; i < s.topics.size(); ++i) {
        const auto& t = s.topics[i];
        if (i != 0) o += ',';
        o += "{\"topic\":";
        js(o, t.topic);
        o += ",\"schema\":";
        js(o, t.schema);
        o += ",\"device_id\":";
        js(o, t.device_id);
        o += ",\"frame_id\":";
        js(o, t.frame_id);
        o += ",\"count\":" + std::to_string(t.count) + "}";
    }
    return o + "]}";
}

std::string recorder_json(const recording::RecorderStatus& r) {
    std::string o = "{\"state\":";
    js(o, recording::to_string(r.state));
    o += ",\"session\":";
    js(o, r.session_id);
    o += ",\"label\":";
    js(o, r.label);
    o += ",\"started_unix_ms\":" + std::to_string(r.started_unix_ms);
    o += ",\"messages\":" + std::to_string(r.messages_written) + ",\"bytes\":" + std::to_string(r.bytes_written);
    o += ",\"dropped\":" + std::to_string(r.dropped) + ",\"queue\":" + std::to_string(r.queue_depth);
    o += ",\"max_queue\":" + std::to_string(r.max_queue_depth) + ",\"max_write_us\":" + std::to_string(r.max_write_latency_us);
    o += ",\"last_error\":";
    js(o, r.last_error);
    return o + "}";
}

std::map<std::string, std::string> args_of(const std::vector<std::byte>& body) {
    std::map<std::string, std::string> args;
    const std::string_view text(reinterpret_cast<const char*>(body.data()), body.size());
    std::size_t pos = 0;
    while (pos < text.size() && args.size() < 8) {
        std::size_t end = text.find('\n', pos);
        if (end == std::string_view::npos) end = text.size();
        const std::string_view line = text.substr(pos, end - pos);
        const std::size_t eq = line.find('=');
        if (eq != std::string_view::npos && eq > 0 && eq <= 32 && line.size() - eq <= 64) args.emplace(std::string(line.substr(0, eq)), std::string(line.substr(eq + 1)));
        pos = end + 1;
    }
    return args;
}

Frame reply(FrameType t, std::uint64_t id, std::string text = {}) {
    Frame f;
    f.type = t;
    f.request_id = id;
    f.text = std::move(text);
    return f;
}

Frame error_reply(const Frame& req, const std::error_code& ec) { return reply(FrameType::error, req.request_id, ec.message()); }

}  // namespace

bool RecordingChannel::handles(FrameType t) noexcept {
    switch (t) {
        case FrameType::record_start:
        case FrameType::record_stop:
        case FrameType::list_recordings:
        case FrameType::open_recording:
        case FrameType::close_recording:
        case FrameType::playback: return true;
        default: return false;
    }
}

bool RecordingChannel::enqueue(robotics::Message&& m, bool mandatory) {
    if (!mandatory && queue_.size() >= kMaxQueue) return false;
    queue_.push_back(Queued{player_ ? player_->status().epoch : 0, std::move(m)});
    return true;
}

Frame RecordingChannel::open_session(const Frame& req) {
    if (auto ec = svc_.authorize_playback(who_)) return error_reply(req, ec);
    auto r = svc_.open(who_, req.topic);
    if (auto* ec = std::get_if<std::error_code>(&r)) return error_reply(req, *ec);
    reader_ = std::get<std::shared_ptr<recording::RecordingReader>>(std::move(r));
    player_ = std::make_unique<recording::Player>(reader_);
    queue_.clear();
    player_->stop([this](robotics::Message&& m, bool mand) { return enqueue(std::move(m), mand); });  // position at the start, first snapshot queued
    return reply(FrameType::ack, req.request_id, reader_->info().id);
}

Frame RecordingChannel::playback_command(const Frame& req) {
    if (!player_) return reply(FrameType::error, req.request_id, "not in playback mode");
    if (auto ec = svc_.authorize_playback(who_)) return error_reply(req, ec);
    const auto a = args_of(req.body);
    const auto sink = [this](robotics::Message&& m, bool mand) { return enqueue(std::move(m), mand); };
    const std::string& c = req.text;
    if (c == "play") {
        player_->play(sink);
    } else if (c == "pause") {
        player_->pause();
    } else if (c == "stop") {
        queue_.clear();
        player_->stop(sink);
    } else if (c == "begin") {
        queue_.clear();
        player_->jump_begin(sink);
    } else if (c == "end") {
        queue_.clear();
        player_->jump_end(sink);
    } else if (c == "seek") {
        const auto it = a.find("ns");
        if (it == a.end() || it->second.empty()) return reply(FrameType::error, req.request_id, "seek needs ns");
        char* end = nullptr;
        errno = 0;
        const long long v = std::strtoll(it->second.c_str(), &end, 10);
        if (*end != '\0' || errno != 0) return reply(FrameType::error, req.request_id, "seek: ns is not an integer");
        queue_.clear();
        player_->seek(v, sink);
    } else if (c == "step") {
        const auto it = a.find("dir");
        const int dir = (it != a.end() && it->second == "-1") ? -1 : 1;
        if (it != a.end() && it->second != "1" && it->second != "-1") return reply(FrameType::error, req.request_id, "step: dir must be 1 or -1");
        if (dir < 0) queue_.clear();  // a backwards step re-sends the state at the earlier time
        player_->step(dir, sink);
    } else if (c == "speed") {
        const auto it = a.find("x");
        char* end = nullptr;
        const double v = it == a.end() ? 0.0 : std::strtod(it->second.c_str(), &end);
        if (it == a.end() || *end != '\0' || !player_->set_speed(v)) return reply(FrameType::error, req.request_id, "unsupported playback speed");
    } else {
        return reply(FrameType::error, req.request_id, "unknown playback command");
    }
    return reply(FrameType::ack, req.request_id);
}

Frame RecordingChannel::handle(const Frame& req) {
    switch (req.type) {
        case FrameType::record_start: {
            auto r = svc_.start(who_, req.text);
            if (auto* ec = std::get_if<std::error_code>(&r)) return error_reply(req, *ec);
            return reply(FrameType::ack, req.request_id, std::get<std::string>(r));
        }
        case FrameType::record_stop: {
            auto r = svc_.stop(who_);
            if (auto* ec = std::get_if<std::error_code>(&r)) return error_reply(req, *ec);
            const auto& i = std::get<recording::SessionInfo>(r);
            return reply(FrameType::ack, req.request_id, i.id + ": " + std::to_string(i.message_count) + " messages, " + std::to_string(i.dropped) + " dropped");
        }
        case FrameType::list_recordings: {
            std::string o = "{\"sessions\":[";
            const auto sessions = svc_.list(who_);
            for (std::size_t i = 0; i < sessions.size(); ++i) {
                if (i != 0) o += ',';
                o += session_json(sessions[i]);
            }
            o += "],\"recording\":" + recorder_json(svc_.status()) + "}";
            return reply(FrameType::recordings, req.request_id, std::move(o));
        }
        case FrameType::open_recording: return open_session(req);
        case FrameType::close_recording:
            close();
            return reply(FrameType::ack, req.request_id);
        case FrameType::playback: return playback_command(req);
        default: return reply(FrameType::error, req.request_id, "unsupported frame type");
    }
}

void RecordingChannel::tick(std::int64_t dt_ns) {
    if (player_) player_->tick(dt_ns, [this](robotics::Message&& m, bool mand) { return enqueue(std::move(m), mand); });
}

void RecordingChannel::close() {
    player_.reset();
    reader_.reset();
    queue_.clear();
}

std::string RecordingChannel::state_json() const {
    std::string o = player_ ? "{\"mode\":\"playback\"" : "{\"mode\":\"live\"";
    o += ",\"recording\":" + recorder_json(svc_.status());
    if (player_) {
        const recording::PlayerStatus s = player_->status();
        o += ",\"playback\":{\"session\":";
        js(o, reader_->info().id);
        o += ",\"state\":";
        js(o, recording::to_string(s.state));
        o += ",\"position_ns\":" + ns(s.position_ns) + ",\"start_ns\":" + ns(s.start_ns) + ",\"end_ns\":" + ns(s.end_ns);
        char sp[32];
        std::snprintf(sp, sizeof sp, "%g", s.speed);
        o += std::string(",\"speed\":") + sp + ",\"epoch\":" + std::to_string(s.epoch);
        o += ",\"messages\":" + std::to_string(s.message_count) + ",\"next\":" + std::to_string(s.next_index);
        o += ",\"error\":";
        js(o, s.error);
        o += ",\"info\":" + session_json(reader_->info()) + "}";
    }
    return o + "}";
}

std::vector<Frame> RecordingChannel::drain(std::size_t max) {
    std::vector<Frame> out;
    const std::string st = state_json();
    const auto now = std::chrono::steady_clock::now();
    // The playhead moves constantly while playing: a change of position alone is pushed at most every 250 ms;
    // any other change (mode, epoch, state, speed, error, recording status) is pushed at once; a keep-alive goes out every second.
    const auto strip = [](std::string s) {
        // Values that change continuously (playhead, counters, queue depth) do not make a state "structural".
        for (const char* key : {"position_ns", "messages", "bytes", "queue", "max_queue", "max_write_us", "dropped", "next", "started_unix_ms"}) {
            const std::string k = std::string("\"") + key + "\":";
            for (std::size_t p = s.find(k); p != std::string::npos; p = s.find(k, p + k.size())) {
                std::size_t from = p + k.size(), to = from;
                if (to < s.size() && s[to] == '"') ++to;
                while (to < s.size() && std::isdigit(static_cast<unsigned char>(s[to]))) ++to;
                if (to < s.size() && s[from] == '"' && s[to] == '"') ++to;
                s.erase(from, to - from);
            }
        }
        return s;
    };
    const bool structural = strip(st) != strip(last_state_);
    const bool moved = st != last_state_ && now - last_state_at_ >= std::chrono::milliseconds(250);
    if (structural || moved || now - last_state_at_ >= std::chrono::milliseconds(1000)) {
        out.push_back(reply(FrameType::state, 0, st));
        last_state_ = st;
        last_state_at_ = now;
    }
    const std::uint64_t epoch = player_ ? player_->status().epoch : 0;
    while (!queue_.empty() && out.size() < max) {
        Queued q = std::move(queue_.front());
        queue_.pop_front();
        if (q.epoch != epoch) continue;  // stale: queued before a discontinuity
        Frame f;
        f.type = FrameType::data;
        f.request_id = q.epoch;
        f.topic = q.message.topic;
        f.text = reader_->info().id;
        f.body = robotics::encode(q.message);
        out.push_back(std::move(f));
    }
    return out;
}

}  // namespace blackbox::gateway
