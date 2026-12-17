#pragma once

// bb-recording / recorder: appends published telemetry to one CEAREC session without ever doing disk I/O on
// the thread that publishes.
//
//   publisher thread --offer()--> bounded queue --(writer thread)--> batched write_at() + periodic sync()
//
// Nothing is lost silently: when the queue is full (or the session is over its size limit, or the disk failed)
// the message is dropped, counted, and the loss is written to the file as a GAP record (when the disk still
// works) and reported in status() (state `degraded` / `failed`). The pump thread is never blocked.

#include "blackbox/recording/format.hpp"
#include "blackbox/robotics/bus.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace blackbox::recording {

struct RecorderOptions {
    std::size_t max_queue_messages{4096};
    std::size_t max_queue_bytes{64u << 20};
    std::uint64_t max_session_bytes{4ull << 30};
    std::chrono::milliseconds sync_interval{1000};
    std::size_t batch_bytes{1u << 20};
};

enum class RecorderState : std::uint8_t {
    idle,        ///< not recording
    recording,   ///< healthy
    degraded,    ///< recording, but messages were dropped (queue full / size limit): see `dropped`
    failed,      ///< a write failed: the recorder stopped; the file is recoverable up to the last complete record
};
[[nodiscard]] std::string_view to_string(RecorderState s) noexcept;

struct RecorderStatus {
    RecorderState state{RecorderState::idle};
    std::string session_id, label, tenant;
    std::int64_t started_unix_ms{0};
    std::uint64_t messages_written{0};
    std::uint64_t bytes_written{0};
    std::uint64_t dropped{0};
    std::uint64_t queue_depth{0};
    std::uint64_t queue_bytes{0};
    std::uint64_t max_queue_depth{0};
    std::uint64_t last_write_latency_us{0};
    std::uint64_t max_write_latency_us{0};
    std::string last_error;
};

class Recorder {
public:
    using Clock = std::function<std::int64_t()>;  ///< Unix milliseconds
    Recorder(storage::lsm::FileSystem& fs, RecorderOptions options, Clock clock_ms);
    ~Recorder();
    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;

    /// Creates "<id>.cear" (already_exists if present), writes the header and session record durably,
    /// and starts the writer. Only one session at a time (already_recording).
    [[nodiscard]] Result<std::string> start(std::string id, std::string label, std::string tenant);
    /// Non-blocking. False if the message was dropped (and counted).
    bool offer(const robotics::TopicInfo& topic, const robotics::Message& message);
    /// Drains the queue, writes summary + index + footer, syncs and closes. On a failed recording returns
    /// RecordingErrc::failed (the partial file stays recoverable).
    [[nodiscard]] Result<SessionInfo> stop();
    [[nodiscard]] RecorderStatus status() const;
    [[nodiscard]] bool active() const;
    /// Blocks until everything offered so far is written (queue empty, writer idle), or the timeout passes.
    /// For tests and orderly hand-offs; the publishing path never calls it.
    bool wait_flushed(std::chrono::milliseconds timeout);

private:
    struct Item {
        robotics::TopicInfo topic;
        robotics::Message message;
        std::size_t bytes{0};
    };
    void run();
    void flush(std::vector<std::byte>& batch);
    void fail(const std::error_code& ec);
    [[nodiscard]] std::error_code finalize(SessionInfo& out);

    storage::lsm::FileSystem& fs_;
    const RecorderOptions opt_;
    const Clock clock_;

    mutable std::mutex mutex_;  // guards everything below except the writer-private state
    std::condition_variable cv_;
    std::condition_variable idle_cv_;
    bool busy_{false};  ///< the writer holds items it has not finished writing
    std::deque<Item> queue_;
    std::size_t queue_bytes_{0};
    bool running_{false};
    bool stopping_{false};
    RecorderStatus status_;
    std::uint64_t unrecorded_drops_{0};  ///< drops not yet written to the file as a GAP record
    std::string drop_reason_;
    std::thread writer_;

    // writer-thread state
    std::shared_ptr<storage::LogStorage> file_;
    std::uint64_t offset_{0};
    SessionInfo info_;
    std::vector<Locator> index_;
    std::map<std::string, std::uint16_t> topic_ids_;
    std::int64_t last_timeline_{0};
    std::chrono::steady_clock::time_point last_sync_;
};

}  // namespace blackbox::recording
