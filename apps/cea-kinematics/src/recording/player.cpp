#include "blackbox/recording/player.hpp"

#include <algorithm>
#include <cmath>

namespace blackbox::recording {

std::string_view to_string(PlayState s) noexcept {
    switch (s) {
        case PlayState::stopped: return "stopped";
        case PlayState::paused: return "paused";
        case PlayState::playing: return "playing";
        case PlayState::ended: return "ended";
    }
    return "?";
}

Player::Player(std::shared_ptr<RecordingReader> reader, PlayerOptions options) : reader_(std::move(reader)), opt_(options) {
    const SessionInfo& i = reader_->info();
    st_.start_ns = i.start_ns;
    st_.end_ns = i.end_ns;
    st_.position_ns = i.start_ns;
    st_.message_count = reader_->message_count();
}

const std::vector<double>& Player::speeds() {
    static const std::vector<double> s{0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0};
    return s;
}

PlayerStatus Player::status() const {
    PlayerStatus s = st_;
    s.next_index = next_;
    return s;
}

bool Player::set_speed(double speed) {
    if (std::find(speeds().begin(), speeds().end(), speed) == speeds().end()) return false;
    st_.speed = speed;
    return true;
}

void Player::set_error(const std::error_code& ec) {
    st_.error = ec.message();
    if (st_.state == PlayState::playing) st_.state = PlayState::paused;
}

bool Player::emit(std::size_t index, bool mandatory, const Sink& sink) {
    auto r = reader_->read(index);
    if (auto* ec = std::get_if<std::error_code>(&r)) {
        set_error(*ec);
        return false;
    }
    robotics::Message m = std::get<robotics::Message>(std::move(r));
    const auto src = m.metadata.find("source");
    if (src != m.metadata.end()) m.metadata["origin_source"] = src->second;
    m.metadata["source"] = "recorded";
    m.metadata["recording"] = reader_->info().id;
    return sink(std::move(m), mandatory);
}

void Player::snapshot(const Sink& sink) {
    const SessionInfo& info = reader_->info();
    std::vector<std::uint32_t> picks;
    for (std::size_t t = 0; t < info.topics.size(); ++t) {
        const auto& v = reader_->topic_messages(static_cast<std::uint16_t>(t));
        const auto end = std::upper_bound(v.begin(), v.end(), st_.position_ns, [&](std::int64_t pos, std::uint32_t idx) { return pos < reader_->locator(idx).timeline_ns; });
        const std::size_t have = static_cast<std::size_t>(end - v.begin());
        const bool bulky = info.topics[t].schema == "PointCloud" || info.topics[t].schema == "CameraFrame" || info.topics[t].schema == "TriangleMesh";
        const std::size_t take = std::min(have, bulky ? std::size_t{1} : opt_.snapshot_history);
        picks.insert(picks.end(), end - static_cast<std::ptrdiff_t>(take), end);
    }
    std::sort(picks.begin(), picks.end());
    for (const std::uint32_t idx : picks)
        if (!emit(idx, true, sink)) return;
}

void Player::seek(std::int64_t ns, const Sink& sink) {
    st_.position_ns = std::clamp(ns, st_.start_ns, st_.end_ns);
    next_ = reader_->upper_bound(st_.position_ns);
    ++st_.epoch;
    st_.error.clear();
    if (st_.state == PlayState::ended || st_.state == PlayState::stopped) st_.state = PlayState::paused;
    snapshot(sink);
    if (next_ >= st_.message_count && st_.position_ns >= st_.end_ns && st_.message_count > 0 && st_.state == PlayState::playing) st_.state = PlayState::ended;
}

void Player::stop(const Sink& sink) {
    seek(st_.start_ns, sink);
    st_.state = PlayState::stopped;
}

void Player::jump_end(const Sink& sink) {
    seek(st_.end_ns, sink);
    st_.state = PlayState::ended;
}

void Player::play(const Sink& sink) {
    if (st_.state == PlayState::ended || (st_.message_count > 0 && next_ >= st_.message_count && st_.position_ns >= st_.end_ns)) seek(st_.start_ns, sink);
    if (!st_.error.empty()) return;  // a corrupt recording does not resume until the user seeks
    st_.state = PlayState::playing;
}

void Player::pause() {
    if (st_.state == PlayState::playing) st_.state = PlayState::paused;
}

void Player::step(int direction, const Sink& sink) {
    pause();
    if (st_.state == PlayState::stopped || st_.state == PlayState::ended) st_.state = PlayState::paused;
    if (direction > 0) {
        if (next_ >= st_.message_count) {
            jump_end(sink);
            return;
        }
        const std::int64_t t = reader_->locator(next_).timeline_ns;
        while (next_ < st_.message_count && reader_->locator(next_).timeline_ns == t) {
            if (!emit(next_, true, sink)) return;
            ++next_;
        }
        st_.position_ns = t;
        // stepping is a deliberate move, not a discontinuity: the epoch is unchanged
    } else {
        const std::size_t idx = reader_->lower_bound(st_.position_ns);
        seek(idx == 0 ? st_.start_ns : reader_->locator(idx - 1).timeline_ns, sink);
        if (st_.state != PlayState::paused) st_.state = PlayState::paused;
    }
}

void Player::tick(std::int64_t dt_ns, const Sink& sink) {
    if (st_.state != PlayState::playing || dt_ns <= 0) return;
    const double adv = std::floor(static_cast<double>(dt_ns) * st_.speed);
    st_.position_ns = std::min(st_.end_ns, st_.position_ns + static_cast<std::int64_t>(adv));
    std::size_t emitted = 0;
    while (next_ < st_.message_count && reader_->locator(next_).timeline_ns <= st_.position_ns && emitted < opt_.max_emit_per_tick) {
        if (!emit(next_, false, sink)) {
            if (st_.error.empty()) st_.position_ns = std::min(st_.position_ns, reader_->locator(next_).timeline_ns);  // refused: hold position and retry
            return;
        }
        ++next_;
        ++emitted;
    }
    if (next_ >= st_.message_count && st_.position_ns >= st_.end_ns) st_.state = PlayState::ended;
}

}  // namespace blackbox::recording
