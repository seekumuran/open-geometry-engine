#include "dev_stack.hpp"

#include "blackbox/hitl/ed25519.hpp"

#include <random>
#include <stdexcept>

namespace cea::studio {
namespace {

constexpr const char* kTenant = "studio";

constexpr const char* kPolicy = R"({
  "version": "cea-studio-dev-1",
  "roles": {
    "operator": {"grants": [
      {"actions": ["device.*", "topic.*", "recording.*", "geometry.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*", "robotics/geometry/*"]}]},
    "viewer": {"grants": [
      {"actions": ["device.read", "topic.subscribe", "recording.read", "recording.play", "geometry.read"],
       "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*", "robotics/geometry/*"]}]}
  }
})";

policy::Principal principal(std::string subject, std::string role, std::int64_t now_ms, std::int64_t ttl_ms) {
    policy::Principal p;
    p.subject = std::move(subject);
    p.tenant = kTenant;
    p.roles = {std::move(role)};
    p.clearance = policy::Sensitivity::internal;
    p.not_before_ms = now_ms - 60'000;
    p.expires_ms = now_ms + ttl_ms;
    return p;
}

std::vector<std::byte> random_secret() {
    std::random_device rd;
    std::vector<std::byte> s(32);
    for (auto& b : s) b = static_cast<std::byte>(rd() & 0xFF);
    return s;
}

}  // namespace

DevStack::DevStack(std::function<std::int64_t()> clock_ms, std::function<std::int64_t()> clock_ns, std::shared_ptr<storage::lsm::FileSystem> recordings,
                   recording::RecorderOptions recorder_options, std::filesystem::path geometry_dir, std::filesystem::path ogen_executable)
    : clock_ms_(std::move(clock_ms)), clock_ns_(std::move(clock_ns)), recordings_fs_(std::move(recordings)) {
    if (!clock_ns_) clock_ns_ = [this] { return clock_ms_() * 1'000'000; };
    auto parsed = policy::PolicySet::parse_json(kPolicy);
    if (auto* err = std::get_if<policy::PolicyError>(&parsed)) throw std::runtime_error("policy: " + policy::to_string(*err));
    policy_set_ = std::get<std::shared_ptr<const policy::PolicySet>>(parsed);
    engine_ = std::make_unique<policy::PolicyEngine>(policy_set_, &audit_log_);

    hitl::ed25519::Seed seed{};
    std::random_device rd;
    for (auto& b : seed) b = static_cast<std::byte>(rd() & 0xFF);
    if (auto ec = ledger::AuditLedger::open(nullptr, seed, {}, clock_ms_, ledger_)) throw std::runtime_error(ec.message());

    access_ = std::make_unique<robotics::AccessControl>(engine_.get(), ledger_.get(), clock_ms_);
    registry_ = std::make_unique<robotics::DeviceRegistry>(*access_);
    bus_ = std::make_unique<robotics::TopicBus>(*access_, *registry_, [this] { return clock_ns_(); });
    manager_ = std::make_unique<robotics::DeviceManager>(*access_, *registry_, *bus_);
    if (!recordings_fs_) recordings_fs_ = std::make_shared<storage::lsm::MemoryFileSystem>();
    recordings_ = std::make_unique<recording::RecordingService>(*recordings_fs_, *access_, *bus_, recorder_options);

    authority_ = std::make_unique<policy::CredentialAuthority>("studio-dev");
    if (!authority_->add_key("studio-dev", random_secret())) throw std::runtime_error("credential key");
    authenticator_ = std::make_unique<gateway::CredentialAuthenticator>(*authority_, clock_ms_);
    if (!geometry_dir.empty()) {
        // Geometry rides on the existing policy engine and audit ledger (robotics::GeometryService -> AccessControl); the library only
        // knows files. OGEN is optional: without an executable the Studio reports "not configured" and nothing else changes.
        geometry_library_ = std::make_unique<geometry::GeometryLibrary>(geometry_dir);
        geometry_service_ = std::make_unique<robotics::GeometryService>(*access_, *geometry_library_);
        if (!ogen_executable.empty()) {
            geometry::OgenConfig oc;
            oc.executable = std::move(ogen_executable);
            oc.work_dir = geometry_dir / ".ogen-work";
            ogen_ = std::make_unique<geometry::OgenService>(std::make_shared<geometry::OgenAdapter>(std::move(oc)));
            geometry_service_->set_ogen_status([this] { return ogen_->status_json(); });
        }
    }
    gateway_ = std::make_unique<gateway::Gateway>(*authenticator_, *bus_, registry_.get(), manager_.get(), recordings_.get(), geometry_service_.get());
    sim_ = principal("svc:sim", "operator", clock_ms_(), 365LL * 24 * 3'600'000);
}

void DevStack::attach_simulators() {
    // Every simulated device goes through the same validated factory the Studio's "create device" command uses,
    // and publishes a "status" topic so faults and lifecycle changes reach the recorder.
    const std::pair<const char*, robotics::DeviceType> fleet[] = {{"rover-1", robotics::DeviceType::rover},
                                                                  {"drone-1", robotics::DeviceType::quadcopter},
                                                                  {"sensor-1", robotics::DeviceType::generic_sensor}};
    for (const auto& [id, type] : fleet) {
        robotics::VirtualDeviceSpec spec;
        spec.id = id;
        spec.tenant = kTenant;
        spec.type = type;
        spec.config["status_topic"] = "true";
        auto created = robotics::create_virtual_device(spec);
        if (!created.ok()) throw std::runtime_error(std::string("create ") + id + ": " + adapters::to_string(created.issues.front()));
        if (auto ec = manager_->attach(sim_, created.device)) throw std::runtime_error(std::string("attach ") + id + ": " + ec.message());
    }
}

robotics::PumpStats DevStack::pump_once(std::int64_t now_ns) { return manager_->pump(sim_, now_ns); }

std::string DevStack::issue_token(std::string_view role, std::int64_t ttl_s) {
    if (role != "viewer" && role != "operator") throw std::invalid_argument("role");
    auto t = authority_->issue(principal("user:" + std::string(role), std::string(role), clock_ms_(), ttl_s * 1000));
    if (auto* ec = std::get_if<std::error_code>(&t)) throw std::runtime_error(ec->message());
    return std::get<std::string>(std::move(t));
}

}  // namespace cea::studio
