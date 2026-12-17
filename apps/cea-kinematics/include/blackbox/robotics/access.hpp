#pragma once

// bb-robotics / access: one place that turns a robotics operation into a CloudCaisson policy
// question and (optionally) an audit-ledger entry. No parallel auth system: it only builds a
// policy::Request and calls the existing PolicyEngine; identities are policy::Principal.
//
// Actions: device.register|read|update|remove|command, topic.register|publish|subscribe.
// Resources: type "robotics", id "device/<id>" or "topic/<name>", tenant-scoped.
// With a null engine every call is permitted (embedded / unit-test use); with an engine, a
// denial is RoboticsErrc::denied. Ledger failures never change the outcome but are counted.

#include "blackbox/ledger/ledger.hpp"
#include "blackbox/policy/policy.hpp"
#include "blackbox/robotics/device.hpp"

#include <atomic>
#include <functional>
#include <string>
#include <string_view>

namespace blackbox::robotics {

class AccessControl {
public:
    using Clock = std::function<std::int64_t()>;  ///< Unix milliseconds.

    AccessControl(policy::PolicyEngine* engine, ledger::AuditLedger* ledger, Clock clock);

    /// Policy check. `approver` is the verified co-signer for dual control, if any.
    [[nodiscard]] std::error_code authorize(const policy::Principal& caller, std::string_view action,
                                            std::string_view resource_id, std::string_view tenant,
                                            const policy::Principal* approver = nullptr) const;

    /// Records a completed operation in the ledger (no-op without one).
    void audit(const policy::Principal& caller, std::string_view action, std::string_view target,
               std::string_view outcome) const;

    [[nodiscard]] std::int64_t now_ms() const { return clock_(); }
    [[nodiscard]] std::uint64_t audit_failures() const noexcept { return audit_failures_.load(); }

private:
    policy::PolicyEngine* engine_;
    ledger::AuditLedger* ledger_;
    Clock clock_;
    mutable std::atomic<std::uint64_t> audit_failures_{0};
};

}  // namespace blackbox::robotics
