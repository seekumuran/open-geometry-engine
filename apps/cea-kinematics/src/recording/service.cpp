#include "blackbox/recording/service.hpp"

#include <ctime>

namespace blackbox::recording {

RecordingService::RecordingService(storage::lsm::FileSystem& fs, robotics::AccessControl& access, robotics::TopicBus& bus, RecorderOptions options)
    : fs_(fs), access_(access), bus_(bus), recorder_(fs, options, [&access] { return access.now_ms(); }), store_(fs) {
    tap_ = bus_.add_tap([this](const robotics::TopicInfo& topic, const robotics::Message& m) {
        const std::string tenant = active_tenant();
        if (!tenant.empty() && topic.tenant == tenant) recorder_.offer(topic, m);
    });
}

RecordingService::~RecordingService() {
    bus_.remove_tap(tap_);
    if (recorder_.active()) (void)recorder_.stop();
}

std::string RecordingService::active_tenant() const {
    const std::lock_guard lock(tenant_mutex_);
    return active_tenant_;
}

bool RecordingService::set_active_tenant(const std::string& tenant, bool only_if_idle) {
    const std::lock_guard lock(tenant_mutex_);
    if (only_if_idle && !active_tenant_.empty()) return false;
    active_tenant_ = tenant;
    return true;
}

std::string RecordingService::new_id() {
    const std::time_t t = static_cast<std::time_t>(access_.now_ms() / 1000);
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y%m%d-%H%M%S", &tm);
    for (;;) {
        char id[64];
        std::snprintf(id, sizeof id, "rec-%s-%03u", buf, counter_++ % 1000);
        if (!fs_.exists(file_name_for(id))) return id;
    }
}

Result<std::string> RecordingService::start(const policy::Principal& caller, std::string label) {
    if (auto ec = access_.authorize(caller, "recording.manage", "recording/session", caller.tenant)) return ec;
    if (!active_tenant().empty()) return std::error_code(RecordingErrc::already_recording);
    std::string id;
    {
        const std::lock_guard lock(mutex_);
        id = new_id();
    }
    // Strip control characters from the free-text label (it is shown in UIs and written to the ledger).
    std::string clean;
    for (const char c : label)
        if (static_cast<unsigned char>(c) >= 0x20 && c != 0x7F) clean += c;
    if (clean.size() > 200) clean.resize(200);
    auto r = recorder_.start(id, clean, caller.tenant);
    if (std::holds_alternative<std::string>(r)) {
        (void)set_active_tenant(caller.tenant, false);
        access_.audit(caller, "recording.start", "recording/" + id, "ok");
    } else {
        access_.audit(caller, "recording.start", "recording/" + id, "failed:" + std::get<std::error_code>(r).message());
    }
    return r;
}

Result<SessionInfo> RecordingService::stop(const policy::Principal& caller) {
    if (auto ec = access_.authorize(caller, "recording.manage", "recording/session", caller.tenant)) return ec;
    {
        const std::string t = active_tenant();
        if (t.empty()) return std::error_code(RecordingErrc::not_recording);
        if (t != caller.tenant) return std::error_code(RecordingErrc::denied);
        (void)set_active_tenant({}, false);  // stop feeding first; stop() then drains what is queued
    }
    const std::string id = recorder_.status().session_id;
    auto r = recorder_.stop();
    if (std::holds_alternative<SessionInfo>(r)) {
        const auto& i = std::get<SessionInfo>(r);
        access_.audit(caller, "recording.stop", "recording/" + id, "ok:" + std::to_string(i.message_count) + " messages, " + std::to_string(i.dropped) + " dropped");
    } else {
        access_.audit(caller, "recording.stop", "recording/" + id, "failed:" + std::get<std::error_code>(r).message());
    }
    return r;
}

std::error_code RecordingService::authorize_playback(const policy::Principal& caller) const {
    return access_.authorize(caller, "recording.play", "recording/playback", caller.tenant);
}

std::vector<SessionInfo> RecordingService::list(const policy::Principal& caller) {
    if (access_.authorize(caller, "recording.read", "recording/list", caller.tenant)) return {};
    const std::lock_guard lock(mutex_);
    std::vector<std::string> skip;
    if (!active_tenant().empty()) skip.push_back(recorder_.status().session_id);
    std::map<std::string, SessionInfo> known;
    for (auto it = open_.begin(); it != open_.end();) {
        if (auto r = it->second.lock()) {
            known.emplace(it->first, r->info());
            ++it;
        } else {
            it = open_.erase(it);
        }
    }
    std::vector<SessionInfo> all = store_.list(skip, known), mine;
    for (SessionInfo& s : all)
        if (s.tenant == caller.tenant) mine.push_back(std::move(s));
    return mine;
}

Result<std::shared_ptr<RecordingReader>> RecordingService::open(const policy::Principal& caller, std::string_view id) {
    if (!valid_session_id(id)) return std::error_code(RecordingErrc::invalid_argument);
    if (auto ec = access_.authorize(caller, "recording.read", "recording/" + std::string(id), caller.tenant)) return ec;
    const std::lock_guard lock(mutex_);
    if (!active_tenant().empty() && recorder_.status().session_id == id) return std::error_code(RecordingErrc::busy);
    std::shared_ptr<RecordingReader> reader;
    if (const auto it = open_.find(std::string(id)); it != open_.end()) reader = it->second.lock();
    if (!reader) {
        auto r = store_.open(id);
        if (auto* ec = std::get_if<std::error_code>(&r)) return *ec;
        reader = std::get<std::shared_ptr<RecordingReader>>(std::move(r));
        open_[std::string(id)] = reader;
    }
    if (reader->info().tenant != caller.tenant) return std::error_code(RecordingErrc::not_found);  // other tenants' sessions do not exist for this caller
    access_.audit(caller, "recording.open", "recording/" + std::string(id), "ok");
    return reader;
}

}  // namespace blackbox::recording
