#include "blackbox/recording/reader.hpp"

#include "blackbox/wire/crc32c.hpp"

#include <algorithm>

namespace blackbox::recording {
namespace {

constexpr std::byte kMagic[6] = {std::byte{'C'}, std::byte{'E'}, std::byte{'A'}, std::byte{'R'}, std::byte{'E'}, std::byte{'C'}};
constexpr std::byte kEnd[8] = {std::byte{'C'}, std::byte{'E'}, std::byte{'A'}, std::byte{'E'}, std::byte{'N'}, std::byte{'D'}, std::byte{'0'}, std::byte{'1'}};

}  // namespace

Result<std::shared_ptr<RecordingReader>> RecordingReader::open(storage::lsm::FileSystem& fs, std::string_view id) {
    if (!valid_session_id(id)) return std::error_code(RecordingErrc::invalid_argument);
    const std::string name = file_name_for(id);
    if (!fs.exists(name)) return std::error_code(RecordingErrc::not_found);
    std::shared_ptr<storage::LogStorage> st;
    if (auto ec = fs.open(name, false, st)) return ec;
    return open_storage(std::move(st), id);
}

Result<std::shared_ptr<RecordingReader>> RecordingReader::open_storage(std::shared_ptr<storage::LogStorage> st, std::string_view id) {
    std::shared_ptr<RecordingReader> r(new RecordingReader());
    r->storage_ = std::move(st);
    std::uint64_t size = 0;
    if (auto ec = r->storage_->size(size)) return ec;
    std::vector<std::byte> head(kHeaderSize);
    std::size_t got = 0;
    if (size < kHeaderSize) return std::error_code(RecordingErrc::bad_format);
    if (auto ec = r->storage_->read_at(0, head, got); ec || got != kHeaderSize) return ec ? ec : std::error_code(RecordingErrc::io_error);
    if (!std::equal(std::begin(kMagic), std::end(kMagic), head.begin()) || head[6] != std::byte{0x1A} || head[7] != std::byte{0x0A})
        return std::error_code(RecordingErrc::bad_format);
    ByteReader hr(std::span<const std::byte>(head).subspan(8));
    const std::uint16_t version = hr.u16();
    if (version != kFormatVersion) return std::error_code(RecordingErrc::unsupported_version);
    r->info_.version = version;
    r->info_.id = std::string(id);
    r->info_.file_bytes = size;
    if (r->load_footer(size)) r->scan(size);  // no usable footer: recover by scanning
    r->build_topic_index();
    return r;
}

std::error_code RecordingReader::read_record(std::uint64_t offset, RecordType& type, std::vector<std::byte>& payload, std::uint64_t limit) {
    std::byte hdr[5];
    std::size_t got = 0;
    if (offset + 5 > limit) return RecordingErrc::corrupt;
    if (auto ec = storage_->read_at(offset, hdr, got); ec) return ec;
    if (got != 5) return RecordingErrc::corrupt;
    ByteReader r(hdr);
    const std::uint32_t len = r.u32();
    const std::uint8_t t = r.u8();
    if (len > kMaxRecordPayload || t < 1 || t > 6 || offset + 5 + len + 4 > limit) return RecordingErrc::corrupt;
    payload.resize(static_cast<std::size_t>(len) + 4);
    if (auto ec = storage_->read_at(offset + 5, payload, got); ec) return ec;
    if (got != payload.size()) return RecordingErrc::corrupt;
    ByteReader c(std::span<const std::byte>(payload).subspan(len));
    const std::uint32_t want = c.u32();
    payload.resize(len);
    const std::byte tb{t};
    if (wire::crc32c_extend(wire::crc32c(std::span(&tb, 1)), payload) != want) return RecordingErrc::corrupt;
    type = static_cast<RecordType>(t);
    return {};
}

std::error_code RecordingReader::load_footer(std::uint64_t size) {
    if (size < kHeaderSize + kFooterSize) return RecordingErrc::corrupt;
    std::byte f[kFooterSize];
    std::size_t got = 0;
    if (auto ec = storage_->read_at(size - kFooterSize, f, got); ec || got != kFooterSize) return RecordingErrc::corrupt;
    if (!std::equal(std::begin(kEnd), std::end(kEnd), f)) return RecordingErrc::corrupt;
    ByteReader r(std::span<const std::byte>(f).subspan(8));
    const std::uint64_t summary_off = r.u64(), index_off = r.u64();
    const std::uint32_t crc = r.u32();
    if (crc != wire::crc32c(std::span<const std::byte>(f, 24))) return RecordingErrc::corrupt;
    const std::uint64_t limit = size - kFooterSize;
    if (summary_off < kHeaderSize || index_off <= summary_off || index_off >= limit) return RecordingErrc::corrupt;

    RecordType t{};
    std::vector<std::byte> payload;
    SessionInfo sum;
    if (read_record(summary_off, t, payload, limit) || t != RecordType::summary || !decode_summary(payload, sum)) return RecordingErrc::corrupt;
    std::vector<Locator> index;
    if (read_record(index_off, t, payload, limit) || t != RecordType::index || !decode_index(payload, index)) return RecordingErrc::corrupt;
    if (index.size() != sum.message_count) return RecordingErrc::corrupt;
    // The index must be time-ordered and point inside the message region.
    for (std::size_t i = 0; i < index.size(); ++i) {
        if (index[i].offset < kHeaderSize || index[i].offset >= summary_off || (i > 0 && index[i].timeline_ns < index[i - 1].timeline_ns))
            return RecordingErrc::corrupt;
    }
    // Session identity comes from the first record.
    if (read_record(kHeaderSize, t, payload, limit) || t != RecordType::session) return RecordingErrc::corrupt;
    SessionInfo s;
    if (!decode_session(payload, s) || s.id != info_.id) return RecordingErrc::corrupt;
    const std::string id = info_.id;
    const std::uint64_t bytes = info_.file_bytes;
    info_ = std::move(sum);
    info_.id = id;
    info_.label = s.label;
    info_.tenant = s.tenant;
    info_.writer = s.writer;
    info_.created_unix_ms = s.created_unix_ms;
    info_.file_bytes = bytes;
    info_.version = kFormatVersion;
    info_.state = SessionState::finalized;
    index_ = std::move(index);
    return {};
}

void RecordingReader::scan(std::uint64_t size) {
    info_.state = SessionState::recovered;
    index_.clear();
    info_.topics.clear();
    info_.gaps.clear();
    info_.dropped = 0;
    std::uint64_t off = kHeaderSize;
    bool have_session = false;
    std::int64_t last_t = 0;
    RecordType t{};
    std::vector<std::byte> payload;
    while (off < size) {
        if (read_record(off, t, payload, size)) break;  // truncated or corrupt: stop here
        const std::uint64_t next = off + 5 + payload.size() + 4;
        if (!have_session) {
            SessionInfo s;
            if (t != RecordType::session || !decode_session(payload, s) || s.id != info_.id) break;
            info_.label = s.label;
            info_.tenant = s.tenant;
            info_.writer = s.writer;
            info_.created_unix_ms = s.created_unix_ms;
            have_session = true;
        } else if (t == RecordType::topic) {
            TopicDef d;
            if (!decode_topic(payload, d) || d.id != info_.topics.size()) break;
            info_.topics.push_back(std::move(d));
        } else if (t == RecordType::message) {
            ByteReader r(payload);
            const std::uint16_t topic = r.u16();
            const std::int64_t tl = r.i64();
            if (!r.ok() || topic >= info_.topics.size() || (!index_.empty() && tl < last_t)) break;
            last_t = tl;
            index_.push_back({tl, off, topic});
            ++info_.topics[topic].count;
        } else if (t == RecordType::gap) {
            Gap g;
            if (!decode_gap(payload, g)) break;
            info_.dropped += g.dropped;
            if (info_.gaps.size() < 1000) info_.gaps.push_back(std::move(g));
        } else {
            break;  // summary/index without a valid footer, or a stray session record
        }
        off = next;
    }
    info_.message_count = index_.size();
    info_.start_ns = index_.empty() ? 0 : index_.front().timeline_ns;
    info_.end_ns = index_.empty() ? 0 : index_.back().timeline_ns;
    if (!have_session) info_.label.clear();
}

void RecordingReader::build_topic_index() {
    by_topic_.assign(info_.topics.size(), {});
    for (std::size_t i = 0; i < index_.size(); ++i) {
        const std::uint16_t tp = index_[i].topic;
        if (tp < by_topic_.size()) by_topic_[tp].push_back(static_cast<std::uint32_t>(i));
    }
}

Result<robotics::Message> RecordingReader::read(std::size_t i) {
    if (i >= index_.size()) return std::error_code(RecordingErrc::invalid_argument);
    const Locator& loc = index_[i];
    RecordType t{};
    std::vector<std::byte> payload;
    {
        const std::lock_guard lock(io_);
        if (auto ec = read_record(loc.offset, t, payload, info_.file_bytes)) return ec;
    }
    if (t != RecordType::message) return std::error_code(RecordingErrc::corrupt);
    ByteReader r(payload);
    const std::uint16_t topic = r.u16();
    const std::int64_t tl = r.i64();
    if (!r.ok() || topic != loc.topic || tl != loc.timeline_ns) return std::error_code(RecordingErrc::corrupt);
    auto m = robotics::decode_message(r.rest());
    if (!m || topic >= info_.topics.size() || m->topic != info_.topics[topic].topic) return std::error_code(RecordingErrc::corrupt);
    return std::move(*m);
}

std::size_t RecordingReader::lower_bound(std::int64_t ns) const noexcept {
    return static_cast<std::size_t>(std::lower_bound(index_.begin(), index_.end(), ns, [](const Locator& l, std::int64_t v) { return l.timeline_ns < v; }) - index_.begin());
}
std::size_t RecordingReader::upper_bound(std::int64_t ns) const noexcept {
    return static_cast<std::size_t>(std::upper_bound(index_.begin(), index_.end(), ns, [](std::int64_t v, const Locator& l) { return v < l.timeline_ns; }) - index_.begin());
}
const std::vector<std::uint32_t>& RecordingReader::topic_messages(std::uint16_t topic) const {
    static const std::vector<std::uint32_t> none;
    return topic < by_topic_.size() ? by_topic_[topic] : none;
}

std::vector<SessionInfo> RecordingStore::list(const std::vector<std::string>& skip, const std::map<std::string, SessionInfo>& known) {
    std::vector<std::string> names;
    std::vector<SessionInfo> out;
    if (fs_.list(names)) return out;
    std::sort(names.begin(), names.end());
    const std::string suffix = kFileSuffix;
    for (const std::string& n : names) {
        if (n.size() <= suffix.size() || n.compare(n.size() - suffix.size(), suffix.size(), suffix) != 0) continue;
        const std::string id = n.substr(0, n.size() - suffix.size());
        if (!valid_session_id(id) || std::find(skip.begin(), skip.end(), id) != skip.end()) continue;
        if (const auto k = known.find(id); k != known.end()) {
            out.push_back(k->second);
            continue;
        }
        auto r = RecordingReader::open(fs_, id);
        if (std::holds_alternative<std::shared_ptr<RecordingReader>>(r)) out.push_back(std::get<std::shared_ptr<RecordingReader>>(r)->info());
    }
    return out;
}

}  // namespace blackbox::recording
