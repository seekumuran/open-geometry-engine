#pragma once

// bb-recording / player: deterministic replay of one recording. The player owns a virtual playhead; the owner
// (the gateway session) advances it with tick(dt_ns), so the same recording plus the same sequence of
// commands and ticks always produces the same messages in the same order. There are no timers or threads here.
//
// Emission: messages are handed to a sink in recorded order, with original device/receive timestamps and
// sequence numbers preserved. The only changes are metadata: source="recorded", origin_source=<the recorded
// source>, recording=<session id>. A sink may refuse an ordinary message (backpressure): the player then holds
// its position and retries on the next tick, so nothing is skipped. After a seek the player emits a "snapshot"
// (the latest message of every topic, plus a short history for plottable topics) so every panel shows the
// state at that moment; snapshot messages are mandatory (the sink must accept them) and bounded.

#include "blackbox/recording/reader.hpp"

#include <functional>

namespace blackbox::recording {

enum class PlayState : std::uint8_t { stopped, paused, playing, ended };
[[nodiscard]] std::string_view to_string(PlayState s) noexcept;

struct PlayerOptions {
    std::size_t snapshot_history{60};  ///< messages per ordinary topic re-sent after a seek (blobs: 1)
    std::size_t max_emit_per_tick{512};
};

struct PlayerStatus {
    PlayState state{PlayState::stopped};
    std::int64_t position_ns{0};
    std::int64_t start_ns{0};
    std::int64_t end_ns{0};
    double speed{1.0};
    std::uint64_t next_index{0};
    std::uint64_t message_count{0};
    std::uint64_t epoch{0};  ///< increments on every discontinuity (open, seek, jump, stop): consumers clear their state
    std::string error;       ///< non-empty after a corrupt record or read failure (playback pauses)
};

class Player {
public:
    /// Returns false to refuse a non-mandatory message.
    using Sink = std::function<bool(robotics::Message&&, bool mandatory)>;

    Player(std::shared_ptr<RecordingReader> reader, PlayerOptions options = {});

    [[nodiscard]] static const std::vector<double>& speeds();
    [[nodiscard]] PlayerStatus status() const;
    [[nodiscard]] const SessionInfo& info() const { return reader_->info(); }

    bool set_speed(double speed);  ///< false if not one of speeds()
    void play(const Sink& sink);
    void pause();
    void stop(const Sink& sink);                          ///< back to the start, stopped
    void seek(std::int64_t timeline_ns, const Sink& sink);  ///< clamps into [start, end]
    void step(int direction, const Sink& sink);           ///< to the next/previous message time; pauses
    void jump_begin(const Sink& sink) { seek(reader_->info().start_ns, sink); }
    void jump_end(const Sink& sink);
    void tick(std::int64_t dt_ns, const Sink& sink);

private:
    void snapshot(const Sink& sink);
    bool emit(std::size_t index, bool mandatory, const Sink& sink);
    void set_error(const std::error_code& ec);

    std::shared_ptr<RecordingReader> reader_;
    PlayerOptions opt_;
    PlayerStatus st_;
    std::size_t next_{0};
};

}  // namespace blackbox::recording
