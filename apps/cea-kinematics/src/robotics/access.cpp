#include "blackbox/robotics/access.hpp"

namespace blackbox::robotics {

AccessControl::AccessControl(policy::PolicyEngine* engine, ledger::AuditLedger* ledger, Clock clock)
    : engine_(engine), ledger_(ledger), clock_(std::move(clock)) {
    if (!clock_) clock_ = policy::system_now_ms;
}

std::error_code AccessControl::authorize(const policy::Principal& caller, std::string_view action,
                                         std::string_view resource_id, std::string_view tenant,
                                         const policy::Principal* approver) const {
    if (engine_ == nullptr) return {};
    policy::Resource resource;
    resource.type = "robotics";
    resource.id = std::string(resource_id);
    resource.tenant_scoped = true;
    resource.tenant = std::string(tenant);
    resource.sensitivity = policy::Sensitivity::internal;
    policy::Request request;
    request.subject = &caller;
    request.action = std::string(action);
    request.resource = &resource;
    request.env.now_ms = clock_();
    request.env.channel = "robotics";
    request.approver = approver;
    const policy::Decision decision = engine_->authorize(request);
    if (decision.permitted()) return {};
    audit(caller, action, resource.name(), std::string("denied:") + std::string(policy::to_string(decision.code)));
    return RoboticsErrc::denied;
}

void AccessControl::audit(const policy::Principal& caller, std::string_view action, std::string_view target,
                          std::string_view outcome) const {
    if (ledger_ == nullptr) return;
    ledger::Entry e;
    e.kind = ledger::EntryKind::custom;
    e.source = "bb-robotics";
    e.actor = caller.subject;
    e.action = std::string(action);
    e.target = std::string(target);
    e.outcome = std::string(outcome);
    if (ledger_->append(std::move(e))) ++audit_failures_;
}

}  // namespace blackbox::robotics
