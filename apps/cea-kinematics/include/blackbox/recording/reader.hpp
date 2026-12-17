#pragma once

// bb-recording / reader: opens one CEAREC session for random access. Finalized sessions load their footer,
// summary and index; sessions without a valid footer (interrupted recordings, damaged tails) are recovered
// by scanning records from the start, stopping at the first truncated or corrupt one. The file is never modified.

#include "blackbox/recording/format.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <map>
#include <memory>
#include <mutex>

namespace blackbox::recording {

class RecordingReader {
public:
    static constexpr std::size_t npos = static_cast<std::size_t>(-1);

    /// Opens "<id>.cear". Errors: invalid_argument (bad id), not_found, bad_format, unsupported_version, io_error.
    [[nodiscard]] static Result<std::shared_ptr<RecordingReader>> open(storage::lsm::FileSystem& fs, std::string_view id);
    /// Same, from an already opened handle (the store uses this for listing).
    [[nodiscard]] static Result<std::shared_ptr<RecordingReader>> open_storage(std::shared_ptr<storage::LogStorage> storage, std::string_view id);

    [[nodiscard]] const SessionInfo& info() const noexcept { return info_; }
    [[nodiscard]] std::size_t message_count() const noexcept { return index_.size(); }
    [[nodiscard]] const Locator& locator(std::size_t i) const { return index_[i]; }

    /// Reads, verifies (checksum, topic id, timeline) and decodes message `i`. `corrupt` on any mismatch.
    [[nodiscard]] Result<robotics::Message> read(std::size_t i);

    /// First message index with timeline >= ns (message_count() if none).
    [[nodiscard]] std::size_t lower_bound(std::int64_t ns) const noexcept;
    /// First message index with timeline > ns.
    [[nodiscard]] std::size_t upper_bound(std::int64_t ns) const noexcept;
    /// Message indices of topic id `topic`, ascending.
    [[nodiscard]] const std::vector<std::uint32_t>& topic_messages(std::uint16_t topic) const;

private:
    RecordingReader() = default;
    [[nodiscard]] std::error_code read_record(std::uint64_t offset, RecordType& type, std::vector<std::byte>& payload, std::uint64_t limit);
    std::error_code load_footer(std::uint64_t size);
    void scan(std::uint64_t size);
    void build_topic_index();

    std::shared_ptr<storage::LogStorage> storage_;
    std::mutex io_;
    SessionInfo info_;
    std::vector<Locator> index_;
    std::vector<std::vector<std::uint32_t>> by_topic_;
};

/// Lists and opens the sessions of one storage namespace. All names are validated; nothing outside
/// "<valid-id>.cear" is ever opened.
class RecordingStore {
public:
    explicit RecordingStore(storage::lsm::FileSystem& fs) : fs_(fs) {}
    /// Sessions in the namespace (ids sorted). Files that are not CEAREC sessions are skipped; `skip` ids
    /// (e.g. the one being recorded) are left out. A damaged file is listed as `recovered` when anything is recoverable.
    /// `known` supplies the info of sessions that are already open elsewhere: real file systems lock a file
    /// exclusively while a handle exists, so those are not opened again.
    [[nodiscard]] std::vector<SessionInfo> list(const std::vector<std::string>& skip = {}, const std::map<std::string, SessionInfo>& known = {});
    [[nodiscard]] Result<std::shared_ptr<RecordingReader>> open(std::string_view id) { return RecordingReader::open(fs_, id); }

private:
    storage::lsm::FileSystem& fs_;
};

}  // namespace blackbox::recording
