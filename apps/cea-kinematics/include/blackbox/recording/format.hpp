#pragma once

// bb-recording / format: the CEAREC v1 recording file format (see docs/RECORDING_FORMAT.md) and the value
// types shared by the recorder, reader and player. Pure byte-level helpers: no I/O here.
//
// One session = one file "<session-id>.cear" in a storage::lsm::FileSystem:
//
//   header   16 B   "CEAREC" 0x1A 0x0A | u16 version | u16 flags | u32 reserved        (all integers little-endian)
//   records  ...    u32 payload_len | u8 type | payload | u32 crc32c(type || payload)
//   summary  1 rec  type 5   topic table + totals           } written when the recording is finalized
//   index    1 rec  type 6   one (timeline_ns, offset, topic) entry per message
//   footer   32 B   "CEAEND01" | u64 summary_offset | u64 index_offset | u32 crc32c(first 24 B) | u32 0
//
// Record types: 1 session, 2 topic definition, 3 message, 4 gap marker (messages the recorder had to drop),
// 5 summary, 6 index. A file without a valid footer (interrupted recording) is recovered by scanning records
// from the start and stopping at the first truncated or corrupt one.

#include "blackbox/robotics/device.hpp"
#include "blackbox/robotics/telemetry.hpp"

#include <cstdint>
#include <span>
#include <string>
#include <system_error>
#include <vector>

namespace blackbox::recording {

inline constexpr std::uint16_t kFormatVersion = 1;
inline constexpr std::size_t kHeaderSize = 16;
inline constexpr std::size_t kFooterSize = 32;
inline constexpr std::size_t kMaxRecordPayload = 80u << 20;
inline constexpr char kFileSuffix[] = ".cear";

enum class RecordType : std::uint8_t { session = 1, topic = 2, message = 3, gap = 4, summary = 5, index = 6 };

enum class RecordingErrc {
    invalid_argument = 1,
    already_exists,
    not_found,
    busy,            ///< the session is being recorded / is already open
    bad_format,      ///< not a CEAREC file
    unsupported_version,
    corrupt,         ///< a record failed its checksum or is malformed
    io_error,
    limit_reached,   ///< session size/message limit
    not_recording,
    already_recording,
    denied,
    failed,          ///< the recorder hit a write error and stopped
};

[[nodiscard]] const std::error_category& recording_category() noexcept;
[[nodiscard]] std::error_code make_error_code(RecordingErrc code) noexcept;

template <typename T>
using Result = std::variant<T, std::error_code>;

/// Session ids are generated server side and validated everywhere a client names one:
/// 1-48 characters of [a-z0-9-], starting with a letter or digit. No path separators, dots or spaces.
[[nodiscard]] bool valid_session_id(std::string_view id) noexcept;
[[nodiscard]] std::string file_name_for(std::string_view id);

struct TopicDef {
    std::uint16_t id{0};
    std::string topic, schema, device_id, frame_id;
    std::uint64_t count{0};
    friend bool operator==(const TopicDef&, const TopicDef&) = default;
};

struct Gap {
    std::int64_t timeline_ns{0};
    std::uint64_t dropped{0};
    std::string reason;
    friend bool operator==(const Gap&, const Gap&) = default;
};

enum class SessionState : std::uint8_t {
    finalized = 0,  ///< valid footer and index
    recovered = 1,  ///< no valid footer: rebuilt by scanning (interrupted recording or damaged tail)
};
[[nodiscard]] std::string_view to_string(SessionState s) noexcept;

struct SessionInfo {
    std::string id, label, tenant, writer;
    std::int64_t created_unix_ms{0};
    std::int64_t start_ns{0}, end_ns{0};  ///< first / last message on the timeline (equal when empty)
    std::uint64_t message_count{0};
    std::uint64_t dropped{0};
    std::uint64_t file_bytes{0};
    std::uint16_t version{kFormatVersion};
    SessionState state{SessionState::finalized};
    std::vector<TopicDef> topics;
    std::vector<Gap> gaps;  ///< at most 1000 are kept
};

struct Locator {
    std::int64_t timeline_ns{0};  ///< monotonic non-decreasing across the file
    std::uint64_t offset{0};      ///< offset of the record header
    std::uint16_t topic{0};
};

// ---- little-endian byte helpers ------------------------------------------------------------------------------
class ByteWriter {
public:
    void u8(std::uint8_t v) { out_.push_back(static_cast<std::byte>(v)); }
    void u16(std::uint16_t v) { le(v, 2); }
    void u32(std::uint32_t v) { le(v, 4); }
    void u64(std::uint64_t v) { le(v, 8); }
    void i64(std::int64_t v) { u64(static_cast<std::uint64_t>(v)); }
    void str(std::string_view s);  ///< u16 length + bytes (truncated at 65535)
    void bytes(std::span<const std::byte> b) { out_.insert(out_.end(), b.begin(), b.end()); }
    [[nodiscard]] std::vector<std::byte>& data() noexcept { return out_; }

private:
    void le(std::uint64_t v, int n) {
        for (int i = 0; i < n; ++i) out_.push_back(static_cast<std::byte>((v >> (8 * i)) & 0xFF));
    }
    std::vector<std::byte> out_;
};

class ByteReader {
public:
    explicit ByteReader(std::span<const std::byte> in) : in_(in) {}
    std::uint8_t u8();
    std::uint16_t u16() { return static_cast<std::uint16_t>(le(2)); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(le(4)); }
    std::uint64_t u64() { return le(8); }
    std::int64_t i64() { return static_cast<std::int64_t>(u64()); }
    std::string str();
    [[nodiscard]] std::span<const std::byte> rest() const noexcept { return in_; }
    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] bool at_end() const noexcept { return in_.empty(); }

private:
    std::uint64_t le(int n);
    std::span<const std::byte> in_;
    bool ok_{true};
};

/// Frames a record: u32 length | u8 type | payload | u32 crc32c(type || payload).
[[nodiscard]] std::vector<std::byte> frame_record(RecordType type, std::span<const std::byte> payload);
void append_record(std::vector<std::byte>& out, RecordType type, std::span<const std::byte> payload);

[[nodiscard]] std::vector<std::byte> file_header();
[[nodiscard]] std::vector<std::byte> file_footer(std::uint64_t summary_offset, std::uint64_t index_offset);

// ---- record payload encodings ------------------------------------------------------------------------------------
[[nodiscard]] std::vector<std::byte> encode_session(const SessionInfo& s);
[[nodiscard]] bool decode_session(std::span<const std::byte> payload, SessionInfo& out);
[[nodiscard]] std::vector<std::byte> encode_topic(const TopicDef& t);
[[nodiscard]] bool decode_topic(std::span<const std::byte> payload, TopicDef& out);
[[nodiscard]] std::vector<std::byte> encode_gap(const Gap& g);
[[nodiscard]] bool decode_gap(std::span<const std::byte> payload, Gap& out);
[[nodiscard]] std::vector<std::byte> encode_summary(const SessionInfo& s);
[[nodiscard]] bool decode_summary(std::span<const std::byte> payload, SessionInfo& out);
[[nodiscard]] std::vector<std::byte> encode_index(const std::vector<Locator>& index);
[[nodiscard]] bool decode_index(std::span<const std::byte> payload, std::vector<Locator>& out);

}  // namespace blackbox::recording

template <>
struct std::is_error_code_enum<blackbox::recording::RecordingErrc> : std::true_type {};
