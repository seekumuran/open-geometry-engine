#pragma once

// bb-gateway (foundation): the transport-independent contracts a Studio client talks to.
// No sockets and no WebSocket server in this milestone; a later transport (WebSocket, or
// CloudCaisson-RPC streams) only has to move encode(Frame) bytes and call Session::handle().
//
//   Authenticator   token -> policy::Principal (CredentialAuthenticator wraps the existing
//                   policy::CredentialAuthority; no parallel auth)
//   Gateway         opens Sessions for authenticated clients
//   Session         one client: subscribe/unsubscribe/publish/list_topics against the TopicBus
//                   as the client's Principal, so policy + tenant isolation apply per frame;
//                   drain() returns pending `data` frames (each carries encode(Message))
//   Frame           the serialization contract (big-endian, magic "GW", bounded, strict decode)

#include "blackbox/analysis/sources.hpp"
#include "blackbox/gateway/frame.hpp"
#include "blackbox/gateway/recording_channel.hpp"
#include "blackbox/policy/credentials.hpp"
#include "blackbox/robotics/bus.hpp"
#include "blackbox/robotics/geometry_service.hpp"
#include "blackbox/robotics/manager.hpp"

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>

namespace blackbox::gateway {

class Authenticator {
public:
    virtual ~Authenticator() = default;
    [[nodiscard]] virtual robotics::Result<policy::Principal> authenticate(std::string_view token) const = 0;
};

class CredentialAuthenticator final : public Authenticator {
public:
    CredentialAuthenticator(const policy::CredentialAuthority& authority, std::function<std::int64_t()> clock_ms)
        : authority_(authority), clock_ms_(std::move(clock_ms)) {}
    [[nodiscard]] robotics::Result<policy::Principal> authenticate(std::string_view token) const override;

private:
    const policy::CredentialAuthority& authority_;
    std::function<std::int64_t()> clock_ms_;
};

class Session {
public:
    Session(std::uint64_t id, policy::Principal principal, robotics::TopicBus& bus,
            robotics::DeviceRegistry* registry = nullptr, robotics::DeviceManager* manager = nullptr,
            recording::RecordingService* recordings = nullptr, robotics::GeometryService* geometry = nullptr)
        : id_(id), principal_(std::move(principal)), bus_(bus), registry_(registry), manager_(manager), geometry_(geometry), recordings_(recordings) {
        if (recordings != nullptr) rec_ = std::make_unique<RecordingChannel>(*recordings, principal_);
    }

    /// Processes one client frame; the reply is an `ack`, `error` or `topics` frame.
    [[nodiscard]] Frame handle(const Frame& request);
    /// Up to `max` pending data frames across all subscriptions.
    [[nodiscard]] std::vector<Frame> drain(std::size_t max = 64);
    void close();
    /// Keeps the live analyzer's bounded queues drained without producing frames (used while the client's socket is backed up).
    void pump_analysis();
    /// Advances this session's playback (if any) by `dt_ns` of wall time.
    void tick_playback(std::int64_t dt_ns);

    [[nodiscard]] std::uint64_t id() const noexcept { return id_; }
    [[nodiscard]] const policy::Principal& principal() const noexcept { return principal_; }

    static constexpr std::size_t kMaxSubscriptions = 64;
    static constexpr std::size_t kMaxDevicesPerTenant = 32;

private:
    std::uint64_t id_;
    policy::Principal principal_;
    robotics::TopicBus& bus_;
    robotics::DeviceRegistry* registry_;
    robotics::DeviceManager* manager_;
    robotics::GeometryService* geometry_;
    recording::RecordingService* recordings_;
    /// Intelligence: analysis of a stored session runs on the caller's thread outside `mutex_` (a long analysis must not stall this
    /// client's live stream); the live analyzer has its own subscriptions and lock.
    [[nodiscard]] Frame analyze(const Frame& request);
    std::atomic<bool> closing_{false};
    std::mutex analysis_mutex_;
    std::unique_ptr<analysis::LiveAnalysis> live_;
    std::mutex mutex_;
    std::map<std::string, std::shared_ptr<robotics::Subscription>, std::less<>> subs_;
    std::unique_ptr<RecordingChannel> rec_;  // null when the gateway has no recording service
};

class Gateway {
public:
    /// `registry` / `manager` are optional; without them list_devices and command are refused.
    Gateway(const Authenticator& auth, robotics::TopicBus& bus, robotics::DeviceRegistry* registry = nullptr,
            robotics::DeviceManager* manager = nullptr, recording::RecordingService* recordings = nullptr,
            robotics::GeometryService* geometry = nullptr)
        : auth_(auth), bus_(bus), registry_(registry), manager_(manager), recordings_(recordings), geometry_(geometry) {}
    /// unauthenticated clients get the authenticator's error code.
    [[nodiscard]] robotics::Result<std::shared_ptr<Session>> open_session(std::string_view token);
    /// Handles the first frame of a connection: an `auth` frame opens a session (reply ack, session
    /// set) or fails (reply error, session null). Any other frame type is an error.
    [[nodiscard]] std::pair<Frame, std::shared_ptr<Session>> authenticate(const Frame& request);
    void close_session(std::uint64_t id);
    [[nodiscard]] std::size_t session_count() const;
    /// Advances every session's playback by `dt_ns` of wall time (called by the server's main loop).
    void tick(std::int64_t dt_ns);

private:
    const Authenticator& auth_;
    robotics::TopicBus& bus_;
    robotics::DeviceRegistry* registry_;
    robotics::DeviceManager* manager_;
    recording::RecordingService* recordings_;
    robotics::GeometryService* geometry_;
    mutable std::mutex mutex_;
    std::uint64_t next_id_{1};
    std::map<std::uint64_t, std::shared_ptr<Session>> sessions_;
};

}  // namespace blackbox::gateway
