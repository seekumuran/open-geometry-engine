#pragma once

// bb-gateway frame contract: the one message every client and server exchanges (big-endian, magic "GW", v1).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace blackbox::gateway {

enum class FrameType : std::uint8_t {
    subscribe = 1,   ///< client -> gateway: topic
    unsubscribe = 2, ///< client -> gateway: topic
    publish = 3,     ///< client -> gateway: body = robotics::encode(Message)
    list_topics = 4, ///< client -> gateway
    data = 5,        ///< gateway -> client: topic, body = robotics::encode(Message)
    auth = 6,        ///< client -> gateway: text = credential token (must be the first frame)
    list_devices = 7,///< client -> gateway
    command = 8,     ///< client -> gateway: topic = device id, text = command name,
                     ///< body = one "key=value" per line; the reply is ack/error (text = message)
    devices = 9,     ///< gateway -> client: text = JSON array of devices the caller may read
    topics = 10,     ///< gateway -> client: text = newline-separated topic names
    record_start = 16,     ///< client -> gateway: text = label; reply ack (text = session id) or error
    record_stop = 17,      ///< client -> gateway; reply ack (text = summary) or error
    list_recordings = 18,  ///< client -> gateway; reply `recordings`
    recordings = 19,       ///< gateway -> client: text = JSON {sessions: [...], recording: {...}}
    open_recording = 20,   ///< client -> gateway: topic = session id -> the session enters playback mode
    close_recording = 21,  ///< client -> gateway: back to live
    playback = 22,         ///< client -> gateway: text = play|pause|stop|seek|step|speed|begin|end, body = key=value lines
    state = 23,            ///< gateway -> client: text = JSON mode / recording / playback state (sent on change)
    create_device = 24,    ///< client -> gateway: topic = new device id, text = type (rover|quadcopter|generic_sensor),
                           ///< body = "key=value" per line (validated virtual-device config); reply ack/error (text = issues)
    remove_device = 25,    ///< client -> gateway: topic = device id; detaches, unregisters its topics and removes it
    list_geometry = 26,    ///< client -> gateway: reply `geometry` (policy action geometry.read, the caller's tenant only)
    geometry = 27,         ///< gateway -> client: text = JSON {"meshes":[...],"ogen":{state,...}}
    analyze = 28,          ///< client -> gateway: text = "live" (rolling window of what the caller may subscribe to) or "recording"
                           ///< (topic = session id; read-only analysis of that stored session). Reply `analysis` or error.
    analysis = 29,         ///< gateway -> client: text = JSON report (see analysis::to_json)
    ack = 14,        ///< gateway -> client, echoes request_id
    error = 15,      ///< gateway -> client, text = reason
};

struct Frame {
    FrameType type{FrameType::ack};
    std::uint64_t request_id{0};
    std::string topic;
    std::string text;
    std::vector<std::byte> body;
    friend bool operator==(const Frame&, const Frame&) = default;
};

inline constexpr std::size_t kMaxFrameBytes = 80u << 20;

[[nodiscard]] std::vector<std::byte> encode(const Frame& frame);
/// nullopt for bad magic/version/type, truncation, trailing bytes or oversize lengths.
[[nodiscard]] std::optional<Frame> decode_frame(std::span<const std::byte> bytes);

}  // namespace blackbox::gateway
