#include "blackbox/recording/format.hpp"

#include "blackbox/wire/crc32c.hpp"

#include <algorithm>

namespace blackbox::recording {
namespace {

class Category final : public std::error_category {
public:
    [[nodiscard]] const char* name() const noexcept override { return "blackbox.recording"; }
    [[nodiscard]] std::string message(int c) const override {
        switch (static_cast<RecordingErrc>(c)) {
            case RecordingErrc::invalid_argument: return "invalid argument";
            case RecordingErrc::already_exists: return "recording already exists";
            case RecordingErrc::not_found: return "recording not found";
            case RecordingErrc::busy: return "recording is busy";
            case RecordingErrc::bad_format: return "not a recording file";
            case RecordingErrc::unsupported_version: return "unsupported recording format version";
            case RecordingErrc::corrupt: return "recording data is corrupt";
            case RecordingErrc::io_error: return "storage I/O error";
            case RecordingErrc::limit_reached: return "recording size limit reached";
            case RecordingErrc::not_recording: return "no recording in progress";
            case RecordingErrc::already_recording: return "a recording is already in progress";
            case RecordingErrc::denied: return "denied by policy";
            case RecordingErrc::failed: return "recording stopped after a write error";
        }
        return "unknown recording error";
    }
};

constexpr std::byte kMagic[8] = {std::byte{'C'}, std::byte{'E'}, std::byte{'A'}, std::byte{'R'}, std::byte{'E'}, std::byte{'C'}, std::byte{0x1A}, std::byte{0x0A}};
constexpr std::byte kEnd[8] = {std::byte{'C'}, std::byte{'E'}, std::byte{'A'}, std::byte{'E'}, std::byte{'N'}, std::byte{'D'}, std::byte{'0'}, std::byte{'1'}};

}  // namespace

const std::error_category& recording_category() noexcept {
    static const Category c;
    return c;
}
std::error_code make_error_code(RecordingErrc code) noexcept { return {static_cast<int>(code), recording_category()}; }

bool valid_session_id(std::string_view id) noexcept {
    if (id.empty() || id.size() > 48) return false;
    const auto alnum = [](char c) { return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'); };
    if (!alnum(id.front())) return false;
    return std::all_of(id.begin(), id.end(), [&](char c) { return alnum(c) || c == '-'; });
}

std::string file_name_for(std::string_view id) { return std::string(id) + kFileSuffix; }

std::string_view to_string(SessionState s) noexcept { return s == SessionState::finalized ? "finalized" : "recovered"; }

void ByteWriter::str(std::string_view s) {
    const auto n = static_cast<std::uint16_t>(std::min<std::size_t>(s.size(), 65535));
    u16(n);
    bytes(std::as_bytes(std::span(s.data(), n)));
}

std::uint8_t ByteReader::u8() {
    if (in_.empty()) {
        ok_ = false;
        return 0;
    }
    const auto v = static_cast<std::uint8_t>(in_[0]);
    in_ = in_.subspan(1);
    return v;
}

std::uint64_t ByteReader::le(int n) {
    if (in_.size() < static_cast<std::size_t>(n)) {
        ok_ = false;
        in_ = {};
        return 0;
    }
    std::uint64_t v = 0;
    for (int i = 0; i < n; ++i) v |= static_cast<std::uint64_t>(static_cast<std::uint8_t>(in_[static_cast<std::size_t>(i)])) << (8 * i);
    in_ = in_.subspan(static_cast<std::size_t>(n));
    return v;
}

std::string ByteReader::str() {
    const std::uint16_t n = u16();
    if (!ok_ || in_.size() < n) {
        ok_ = false;
        in_ = {};
        return {};
    }
    std::string s(reinterpret_cast<const char*>(in_.data()), n);
    in_ = in_.subspan(n);
    return s;
}

void append_record(std::vector<std::byte>& out, RecordType type, std::span<const std::byte> payload) {
    ByteWriter w;
    w.u32(static_cast<std::uint32_t>(payload.size()));
    w.u8(static_cast<std::uint8_t>(type));
    w.bytes(payload);
    const std::byte t{static_cast<std::uint8_t>(type)};
    const std::uint32_t crc = wire::crc32c_extend(wire::crc32c(std::span(&t, 1)), payload);
    w.u32(crc);
    out.insert(out.end(), w.data().begin(), w.data().end());
}

std::vector<std::byte> frame_record(RecordType type, std::span<const std::byte> payload) {
    std::vector<std::byte> out;
    out.reserve(payload.size() + 9);
    append_record(out, type, payload);
    return out;
}

std::vector<std::byte> file_header() {
    ByteWriter w;
    w.bytes(kMagic);
    w.u16(kFormatVersion);
    w.u16(0);
    w.u32(0);
    return std::move(w.data());
}

std::vector<std::byte> file_footer(std::uint64_t summary_offset, std::uint64_t index_offset) {
    ByteWriter w;
    w.bytes(kEnd);
    w.u64(summary_offset);
    w.u64(index_offset);
    const std::uint32_t crc = wire::crc32c(std::span<const std::byte>(w.data().data(), w.data().size()));
    w.u32(crc);
    w.u32(0);
    return std::move(w.data());
}

std::vector<std::byte> encode_session(const SessionInfo& s) {
    ByteWriter w;
    w.str(s.id);
    w.str(s.label);
    w.str(s.tenant);
    w.i64(s.created_unix_ms);
    w.str(s.writer);
    return std::move(w.data());
}
bool decode_session(std::span<const std::byte> p, SessionInfo& o) {
    ByteReader r(p);
    o.id = r.str();
    o.label = r.str();
    o.tenant = r.str();
    o.created_unix_ms = r.i64();
    o.writer = r.str();
    return r.ok() && valid_session_id(o.id);
}

std::vector<std::byte> encode_topic(const TopicDef& t) {
    ByteWriter w;
    w.u16(t.id);
    w.str(t.topic);
    w.str(t.schema);
    w.str(t.device_id);
    w.str(t.frame_id);
    return std::move(w.data());
}
bool decode_topic(std::span<const std::byte> p, TopicDef& o) {
    ByteReader r(p);
    o.id = r.u16();
    o.topic = r.str();
    o.schema = r.str();
    o.device_id = r.str();
    o.frame_id = r.str();
    return r.ok();
}

std::vector<std::byte> encode_gap(const Gap& g) {
    ByteWriter w;
    w.i64(g.timeline_ns);
    w.u64(g.dropped);
    w.str(g.reason);
    return std::move(w.data());
}
bool decode_gap(std::span<const std::byte> p, Gap& o) {
    ByteReader r(p);
    o.timeline_ns = r.i64();
    o.dropped = r.u64();
    o.reason = r.str();
    return r.ok();
}

std::vector<std::byte> encode_summary(const SessionInfo& s) {
    ByteWriter w;
    w.i64(s.start_ns);
    w.i64(s.end_ns);
    w.u64(s.message_count);
    w.u64(s.dropped);
    w.u32(static_cast<std::uint32_t>(s.topics.size()));
    for (const TopicDef& t : s.topics) {
        w.u16(t.id);
        w.str(t.topic);
        w.str(t.schema);
        w.str(t.device_id);
        w.str(t.frame_id);
        w.u64(t.count);
    }
    const auto gaps = static_cast<std::uint32_t>(std::min<std::size_t>(s.gaps.size(), 1000));
    w.u32(gaps);
    for (std::uint32_t i = 0; i < gaps; ++i) {
        w.i64(s.gaps[i].timeline_ns);
        w.u64(s.gaps[i].dropped);
        w.str(s.gaps[i].reason);
    }
    return std::move(w.data());
}
bool decode_summary(std::span<const std::byte> p, SessionInfo& o) {
    ByteReader r(p);
    o.start_ns = r.i64();
    o.end_ns = r.i64();
    o.message_count = r.u64();
    o.dropped = r.u64();
    const std::uint32_t nt = r.u32();
    if (!r.ok() || nt > 65535) return false;
    o.topics.clear();
    for (std::uint32_t i = 0; i < nt && r.ok(); ++i) {
        TopicDef t;
        t.id = r.u16();
        t.topic = r.str();
        t.schema = r.str();
        t.device_id = r.str();
        t.frame_id = r.str();
        t.count = r.u64();
        o.topics.push_back(std::move(t));
    }
    const std::uint32_t ng = r.u32();
    if (!r.ok() || ng > 1000) return false;
    o.gaps.clear();
    for (std::uint32_t i = 0; i < ng && r.ok(); ++i) {
        Gap g;
        g.timeline_ns = r.i64();
        g.dropped = r.u64();
        g.reason = r.str();
        o.gaps.push_back(std::move(g));
    }
    return r.ok() && r.at_end();
}

std::vector<std::byte> encode_index(const std::vector<Locator>& index) {
    ByteWriter w;
    w.u64(index.size());
    for (const Locator& l : index) {
        w.i64(l.timeline_ns);
        w.u64(l.offset);
        w.u16(l.topic);
    }
    return std::move(w.data());
}
bool decode_index(std::span<const std::byte> p, std::vector<Locator>& out) {
    ByteReader r(p);
    const std::uint64_t n = r.u64();
    if (!r.ok() || n > p.size() / 18) return false;  // each entry is 18 bytes: refuses absurd counts before allocating
    out.clear();
    out.reserve(static_cast<std::size_t>(n));
    for (std::uint64_t i = 0; i < n && r.ok(); ++i) {
        Locator l;
        l.timeline_ns = r.i64();
        l.offset = r.u64();
        l.topic = r.u16();
        out.push_back(l);
    }
    return r.ok() && r.at_end();
}

}  // namespace blackbox::recording
