#pragma once

// bb-recording / service: the policy-checked, audited front door to recording and playback.
//
//   recording.manage  start / stop a recording        recording.read  list sessions, open one for playback
//
// Resources are "recording/..." under the caller's tenant (AccessControl -> the existing PolicyEngine), and every
// mutation (start, stop) and every open is written to the audit ledger. The service taps the TopicBus so the
// recorder sees exactly what live clients see, per tenant, without touching the publishing path's latency.
// Session ids are generated here; client-supplied ids are validated (recording::valid_session_id) before use.

#include "blackbox/recording/player.hpp"
#include "blackbox/recording/recorder.hpp"
#include "blackbox/robotics/access.hpp"

#include <map>
#include <mutex>

namespace blackbox::recording {

class RecordingService {
public:
    RecordingService(storage::lsm::FileSystem& fs, robotics::AccessControl& access, robotics::TopicBus& bus, RecorderOptions options = {});
    ~RecordingService();
    RecordingService(const RecordingService&) = delete;
    RecordingService& operator=(const RecordingService&) = delete;

    /// Starts recording everything of the caller's tenant. Returns the new session id.
    [[nodiscard]] Result<std::string> start(const policy::Principal& caller, std::string label);
    [[nodiscard]] Result<SessionInfo> stop(const policy::Principal& caller);
    [[nodiscard]] RecorderStatus status() const { return recorder_.status(); }
    /// Waits until everything published so far is on disk (tests, orderly shutdown).
    bool wait_flushed(std::chrono::milliseconds timeout) { return recorder_.wait_flushed(timeout); }
    /// Policy check for playback commands (`recording.play`) in the caller's tenant.
    [[nodiscard]] std::error_code authorize_playback(const policy::Principal& caller) const;

    /// Sessions of the caller's tenant (empty if not permitted). The session being recorded is not listed.
    [[nodiscard]] std::vector<SessionInfo> list(const policy::Principal& caller);
    /// Opens a finished session of the caller's tenant for playback (readers are shared between clients).
    [[nodiscard]] Result<std::shared_ptr<RecordingReader>> open(const policy::Principal& caller, std::string_view id);

private:
    [[nodiscard]] std::string new_id();
    [[nodiscard]] std::string active_tenant() const;
    bool set_active_tenant(const std::string& tenant, bool only_if_idle);

    storage::lsm::FileSystem& fs_;
    robotics::AccessControl& access_;
    robotics::TopicBus& bus_;
    Recorder recorder_;
    RecordingStore store_;
    std::size_t tap_{0};
    mutable std::mutex mutex_;         // open_ and counter_ (may be held across file I/O)
    mutable std::mutex tenant_mutex_;  // active_tenant_ only: taken on the publishing thread, never held across I/O
    std::string active_tenant_;
    std::map<std::string, std::weak_ptr<RecordingReader>> open_;
    std::uint32_t counter_{0};
};

}  // namespace blackbox::recording
