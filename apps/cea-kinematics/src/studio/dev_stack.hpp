#pragma once

// DevStack: the in-process CloudCaisson stack the Studio server runs on: PolicyEngine + in-memory
// AuditLedger + DeviceRegistry + TopicBus + DeviceManager + Gateway, with the deterministic
// simulators attached. It only wires existing components together; it owns no robotics logic.
//
// Principals: "svc:sim" (operator role) owns the simulated devices; UI tokens are issued for
// "user:viewer" (read + subscribe) and "user:operator" (also commands). Credentials are signed
// by a per-process random key, so tokens die with the process.

#include "blackbox/gateway/gateway.hpp"
#include "blackbox/geometry/library.hpp"
#include "blackbox/geometry/ogen.hpp"
#include "blackbox/ledger/ledger.hpp"
#include "blackbox/policy/policy.hpp"
#include "blackbox/recording/service.hpp"
#include "blackbox/storage/lsm/file_system.hpp"
#include "blackbox/robotics/geometry_service.hpp"
#include "blackbox/robotics/sim.hpp"

#include <filesystem>
#include <memory>
#include <string>

namespace cea::studio {

using namespace blackbox;  // NOLINT: namespace alias for brevity inside this directory

class DevStack {
public:
    /// `clock_ns` stamps message receive time; by default it is the real clock at nanosecond resolution
    /// when `clock_ms` is the default, otherwise `clock_ms` scaled (deterministic tests).
    /// `recordings` is where sessions are stored (nullptr: a private in-memory file system, lost on exit).
    explicit DevStack(std::function<std::int64_t()> clock_ms = policy::system_now_ms, std::function<std::int64_t()> clock_ns = nullptr,
                      std::shared_ptr<storage::lsm::FileSystem> recordings = nullptr, recording::RecorderOptions recorder_options = {},
                      std::filesystem::path geometry_dir = {}, std::filesystem::path ogen_executable = {});

    /// Attaches rover-1 (LiDAR), drone-1 (GPS + IMU) and sensor-1 (scalar), all simulated.
    void attach_simulators();
    /// Polls every attached device once and publishes at `now_ns` (device clock = host clock here).
    robotics::PumpStats pump_once(std::int64_t now_ns);
    /// Signs a credential for the given role ("viewer" or "operator") valid for `ttl_s` seconds.
    [[nodiscard]] std::string issue_token(std::string_view role, std::int64_t ttl_s);

    [[nodiscard]] gateway::Gateway& gateway() { return *gateway_; }
    [[nodiscard]] recording::RecordingService& recordings() { return *recordings_; }
    [[nodiscard]] robotics::DeviceRegistry& registry() { return *registry_; }
    [[nodiscard]] robotics::TopicBus& bus() { return *bus_; }
    [[nodiscard]] ledger::AuditLedger& ledger() { return *ledger_; }
    [[nodiscard]] const policy::Principal& sim_principal() const { return sim_; }
    /// null when no geometry directory was given.
    [[nodiscard]] robotics::GeometryService* geometry() { return geometry_service_.get(); }
    [[nodiscard]] geometry::GeometryLibrary* geometry_library() { return geometry_library_.get(); }
    [[nodiscard]] geometry::OgenService* ogen() { return ogen_.get(); }

private:
    std::function<std::int64_t()> clock_ms_;
    std::function<std::int64_t()> clock_ns_;
    std::shared_ptr<const policy::PolicySet> policy_set_;
    policy::AuditLog audit_log_{std::size_t{8192}};  // bounded ring: every publish is a policy decision
    std::unique_ptr<policy::PolicyEngine> engine_;
    std::unique_ptr<ledger::AuditLedger> ledger_;
    std::unique_ptr<robotics::AccessControl> access_;
    std::unique_ptr<robotics::DeviceRegistry> registry_;
    std::unique_ptr<robotics::TopicBus> bus_;
    std::unique_ptr<robotics::DeviceManager> manager_;
    std::shared_ptr<storage::lsm::FileSystem> recordings_fs_;
    std::unique_ptr<recording::RecordingService> recordings_;
    std::unique_ptr<geometry::GeometryLibrary> geometry_library_;
    std::unique_ptr<robotics::GeometryService> geometry_service_;
    std::unique_ptr<geometry::OgenService> ogen_;
    std::unique_ptr<policy::CredentialAuthority> authority_;
    std::unique_ptr<gateway::CredentialAuthenticator> authenticator_;
    std::unique_ptr<gateway::Gateway> gateway_;
    policy::Principal sim_;
};

}  // namespace cea::studio
