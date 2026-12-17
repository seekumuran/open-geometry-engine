#pragma once

// bb-gateway / RecordingChannel: the recording and playback half of one client session.
//
// A session is in exactly one mode:
//   live      - the client sees live topic data (drained by Session as before)
//   playback  - the client sees ONLY this channel's replay of one recording; live data is withheld
//
// Isolation on the wire: every `data` frame a channel emits carries the recording id in `text` and the playback
// epoch in `request_id`; live data frames have an empty `text`. The epoch increments on every discontinuity (open,
// seek, jump, stop), and a `state` frame announcing the new epoch always precedes the data of that epoch, so a
// client can clear its buffers and drop anything that does not match (see ui/src/net/connection.ts).
// Playback is per client: one client's play/seek never affects another's. Messages replayed are the same
// robotics::Message objects the live pipeline carries (tagged source=recorded), so no separate data path exists.

#include "blackbox/gateway/frame.hpp"
#include "blackbox/recording/service.hpp"

#include <chrono>
#include <deque>
#include <memory>

namespace blackbox::gateway {

class RecordingChannel {
public:
    RecordingChannel(recording::RecordingService& service, const policy::Principal& principal) : svc_(service), who_(principal) {}

    /// True for the frame types this channel implements.
    [[nodiscard]] static bool handles(FrameType t) noexcept;
    /// Processes one request frame; returns the reply (ack / error / recordings).
    [[nodiscard]] Frame handle(const Frame& request);

    [[nodiscard]] bool in_playback() const noexcept { return player_ != nullptr; }
    /// Advances the playhead by `dt_ns` of wall time (no-op unless playing).
    void tick(std::int64_t dt_ns);
    /// A `state` frame when something changed (or periodically), then up to `max` queued replay frames.
    [[nodiscard]] std::vector<Frame> drain(std::size_t max);
    /// Leaves playback (if any) and forgets queued replay data.
    void close();

    static constexpr std::size_t kMaxQueue = 1024;  ///< replay messages waiting for the client (snapshots may exceed it, bounded)

private:
    struct Queued {
        std::uint64_t epoch{0};
        robotics::Message message;
    };
    [[nodiscard]] std::string state_json() const;
    bool enqueue(robotics::Message&& m, bool mandatory);
    [[nodiscard]] Frame open_session(const Frame& req);
    [[nodiscard]] Frame playback_command(const Frame& req);

    recording::RecordingService& svc_;
    policy::Principal who_;
    std::shared_ptr<recording::RecordingReader> reader_;
    std::unique_ptr<recording::Player> player_;
    std::deque<Queued> queue_;
    std::string last_state_;
    std::chrono::steady_clock::time_point last_state_at_{};
};

}  // namespace blackbox::gateway
