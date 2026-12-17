#include "blackbox/recording/recorder.hpp"

#include <algorithm>

namespace blackbox::recording {

std::string_view to_string(RecorderState s) noexcept {
    switch (s) {
        case RecorderState::idle: return "idle";
        case RecorderState::recording: return "recording";
        case RecorderState::degraded: return "degraded";
        case RecorderState::failed: return "failed";
    }
    return "?";
}

Recorder::Recorder(storage::lsm::FileSystem& fs, RecorderOptions options, Clock clock_ms) : fs_(fs), opt_(options), clock_(std::move(clock_ms)) {}

Recorder::~Recorder() {
    if (active()) (void)stop();
}

bool Recorder::active() const {
    const std::lock_guard lock(mutex_);
    return running_;
}

RecorderStatus Recorder::status() const {
    const std::lock_guard lock(mutex_);
    RecorderStatus s = status_;
    s.queue_depth = queue_.size();
    s.queue_bytes = queue_bytes_;
    return s;
}

bool Recorder::wait_flushed(std::chrono::milliseconds timeout) {
    std::unique_lock lock(mutex_);
    return idle_cv_.wait_for(lock, timeout, [&] { return !running_ || (queue_.empty() && !busy_) || status_.state == RecorderState::failed; });
}

Result<std::string> Recorder::start(std::string id, std::string label, std::string tenant) {
    if (!valid_session_id(id) || label.size() > 200 || tenant.empty()) return std::error_code(RecordingErrc::invalid_argument);
    {
        const std::lock_guard lock(mutex_);
        if (running_) return std::error_code(RecordingErrc::already_recording);
    }
    const std::string name = file_name_for(id);
    if (fs_.exists(name)) return std::error_code(RecordingErrc::already_exists);
    std::shared_ptr<storage::LogStorage> file;
    if (auto ec = fs_.open(name, true, file)) return ec;

    SessionInfo info;
    info.id = id;
    info.label = std::move(label);
    info.tenant = std::move(tenant);
    info.created_unix_ms = clock_();
    info.writer = "cea-recorder/1";
    std::vector<std::byte> head = file_header();
    append_record(head, RecordType::session, encode_session(info));
    if (auto ec = file->write_at(0, head); ec) {
        file.reset();
        (void)fs_.remove(name);
        return ec;
    }
    if (auto ec = file->sync(); ec) {
        file.reset();
        (void)fs_.remove(name);
        return ec;
    }
    {
        const std::lock_guard lock(mutex_);
        file_ = std::move(file);
        offset_ = head.size();
        info_ = std::move(info);
        index_.clear();
        topic_ids_.clear();
        last_timeline_ = 0;
        last_sync_ = std::chrono::steady_clock::now();
        queue_.clear();
        queue_bytes_ = 0;
        unrecorded_drops_ = 0;
        drop_reason_.clear();
        status_ = RecorderStatus{};
        status_.state = RecorderState::recording;
        status_.session_id = info_.id;
        status_.label = info_.label;
        status_.tenant = info_.tenant;
        status_.started_unix_ms = info_.created_unix_ms;
        status_.bytes_written = offset_;
        running_ = true;
        stopping_ = false;
        writer_ = std::thread([this] { run(); });
    }
    return id;
}

bool Recorder::offer(const robotics::TopicInfo& topic, const robotics::Message& message) {
    const std::size_t bytes = 256 + (message.blob ? message.blob->size() : 0) + message.fields.size() * 48;
    const std::lock_guard lock(mutex_);
    if (!running_ || stopping_) return false;
    const auto drop = [&](const char* reason) {
        ++status_.dropped;
        ++unrecorded_drops_;
        drop_reason_ = reason;
        if (status_.state == RecorderState::recording) status_.state = RecorderState::degraded;
        return false;
    };
    if (status_.state == RecorderState::failed) {
        ++status_.dropped;
        return false;
    }
    if (queue_.size() >= opt_.max_queue_messages || queue_bytes_ + bytes > opt_.max_queue_bytes) return drop("recorder queue full");
    if (status_.bytes_written + queue_bytes_ + bytes > opt_.max_session_bytes) return drop("session size limit reached");
    queue_.push_back(Item{topic, message, bytes});
    queue_bytes_ += bytes;
    status_.max_queue_depth = std::max<std::uint64_t>(status_.max_queue_depth, queue_.size());
    cv_.notify_one();
    return true;
}

void Recorder::fail(const std::error_code& ec) {
    const std::lock_guard lock(mutex_);
    status_.state = RecorderState::failed;
    status_.last_error = ec.message();
    status_.dropped += queue_.size();
    queue_.clear();
    queue_bytes_ = 0;
}

void Recorder::flush(std::vector<std::byte>& batch) {
    if (batch.empty()) return;
    {
        const std::lock_guard lock(mutex_);
        if (status_.state == RecorderState::failed) {
            batch.clear();
            return;
        }
    }
    const auto t0 = std::chrono::steady_clock::now();
    const std::error_code ec = file_->write_at(offset_, batch);
    const auto us = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count());
    if (ec) {
        fail(ec);
        batch.clear();
        return;
    }
    offset_ += batch.size();
    batch.clear();
    const std::lock_guard lock(mutex_);
    status_.bytes_written = offset_;
    status_.last_write_latency_us = us;
    status_.max_write_latency_us = std::max(status_.max_write_latency_us, us);
}

void Recorder::run() {
    std::vector<std::byte> batch;
    for (;;) {
        std::deque<Item> items;
        std::uint64_t gap_dropped = 0;
        std::string gap_reason;
        {
            std::unique_lock lock(mutex_);
            cv_.wait_for(lock, opt_.sync_interval, [&] { return !queue_.empty() || stopping_; });
            items.swap(queue_);
            queue_bytes_ = 0;
            busy_ = !items.empty() || unrecorded_drops_ != 0;
            gap_dropped = std::exchange(unrecorded_drops_, 0);
            gap_reason = drop_reason_;
            if (items.empty() && stopping_ && gap_dropped == 0) return;
        }
        if (gap_dropped != 0) {
            append_record(batch, RecordType::gap, encode_gap(Gap{last_timeline_, gap_dropped, gap_reason}));
            info_.dropped += gap_dropped;
            if (info_.gaps.size() < 1000) info_.gaps.push_back(Gap{last_timeline_, gap_dropped, gap_reason});
        }
        for (Item& it : items) {
            auto found = topic_ids_.find(it.message.topic);
            if (found == topic_ids_.end()) {
                TopicDef d;
                d.id = static_cast<std::uint16_t>(info_.topics.size());
                d.topic = it.message.topic;
                d.schema = it.message.schema;
                d.device_id = it.message.device_id;
                d.frame_id = it.message.frame_id;
                append_record(batch, RecordType::topic, encode_topic(d));
                found = topic_ids_.emplace(d.topic, d.id).first;
                info_.topics.push_back(std::move(d));
                if (info_.topics.size() >= 65535) break;
            }
            const std::uint16_t tid = found->second;
            last_timeline_ = std::max(last_timeline_, it.message.receive_ns);  // monotonic timeline, original stamps kept in the message
            ByteWriter w;
            w.u16(tid);
            w.i64(last_timeline_);
            w.bytes(robotics::encode(it.message));
            index_.push_back(Locator{last_timeline_, offset_ + batch.size(), tid});
            append_record(batch, RecordType::message, w.data());
            ++info_.topics[tid].count;
            {
                const std::lock_guard lock(mutex_);
                ++status_.messages_written;
            }
            if (batch.size() >= opt_.batch_bytes) flush(batch);
        }
        flush(batch);
        if (std::chrono::steady_clock::now() - last_sync_ >= opt_.sync_interval) {
            if (auto ec = file_->sync(); ec) fail(ec);
            last_sync_ = std::chrono::steady_clock::now();
        }
        std::unique_lock lock(mutex_);
        busy_ = false;
        idle_cv_.notify_all();
        if (status_.state == RecorderState::failed) {
            if (stopping_) return;
            cv_.wait(lock, [&] { return stopping_; });  // nothing more can be written: wait for stop()
            return;
        }
    }
}

std::error_code Recorder::finalize(SessionInfo& out) {
    info_.message_count = index_.size();
    info_.start_ns = index_.empty() ? 0 : index_.front().timeline_ns;
    info_.end_ns = index_.empty() ? 0 : index_.back().timeline_ns;
    std::vector<std::byte> tail;
    const std::uint64_t summary_off = offset_;
    append_record(tail, RecordType::summary, encode_summary(info_));
    const std::uint64_t index_off = offset_ + tail.size();
    append_record(tail, RecordType::index, encode_index(index_));
    const std::vector<std::byte> footer = file_footer(summary_off, index_off);
    tail.insert(tail.end(), footer.begin(), footer.end());
    if (auto ec = file_->write_at(offset_, tail)) return ec;
    offset_ += tail.size();
    if (auto ec = file_->sync()) return ec;
    info_.file_bytes = offset_;
    info_.state = SessionState::finalized;
    info_.version = kFormatVersion;
    out = info_;
    return {};
}

Result<SessionInfo> Recorder::stop() {
    {
        const std::lock_guard lock(mutex_);
        if (!running_) return std::error_code(RecordingErrc::not_recording);
        stopping_ = true;
        cv_.notify_all();
    }
    if (writer_.joinable()) writer_.join();
    SessionInfo out;
    std::error_code ec;
    bool failed = false;
    {
        const std::lock_guard lock(mutex_);
        failed = status_.state == RecorderState::failed;
    }
    if (!failed) {
        ec = finalize(out);
        if (ec) fail(ec);
    }
    file_.reset();  // release the (exclusive) file handle
    const std::lock_guard lock(mutex_);
    const bool ok = !failed && !ec;
    running_ = false;
    stopping_ = false;
    if (ok) status_.state = RecorderState::idle;  // a finished session; counters stay readable until the next start
    if (!ok) return std::error_code(RecordingErrc::failed);
    return out;
}

}  // namespace blackbox::recording
