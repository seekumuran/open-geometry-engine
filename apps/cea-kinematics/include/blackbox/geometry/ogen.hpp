#pragma once

// bb-geometry / ogen: the OPTIONAL adapter that lets CEA ask a separately installed OGEN to build CAD geometry.
//
// OGEN stays a separate program. It is never linked (its DLLs are an MSVC C++ ABI and cannot be), its source is never copied,
// and it never calls back into CEA. The adapter launches the OGEN editor as a child process with the documented agent interface
// (PAI, JSON-RPC 2.0, newline-delimited, over the child's stdin/stdout):
//
//     Ogen --pai --pai-write --hidden --project <application-owned directory>
//
// and uses only: initialize, cad.create, cad.set_parameter, cad.get (document), cad.export (stl). One short-lived child per part:
// nothing is left running, so "is OGEN up?" is never a question the rest of the application has to ask.
//
// Safety properties (each covered by tests against a fake PAI peer, and against the real OGEN 1.1.0 where available):
//   * blocking calls run on OgenService's worker thread, never on a simulation pump thread; the queue is bounded;
//   * every wait has a deadline; a hung, crashed, silent, chatty or malformed child is killed and reported, never waited on forever;
//   * every response line is size-limited and strictly parsed and validated (jsonrpc, id, result xor error, expected fields);
//   * the executable path comes from application configuration only; the project directory is application-owned and removed afterwards;
//   * the part name is a bare identifier and the exported file is read from the one location this adapter chose, never from a path OGEN returns;
//   * the engine version must be 1.1.x (the audited and verified release line); anything else is refused, not tried.
// Windows is the only verified platform (OGEN's release is Windows-only); elsewhere the adapter reports itself unavailable.

#include "blackbox/geometry/mesh.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace blackbox::geometry {

struct OgenError {
    std::string code;     ///< ogen.not_configured | unavailable | timeout | crashed | protocol | oversize | rejected | version | request | export | busy | cancelled
    std::string message;
    [[nodiscard]] bool ok() const noexcept { return code.empty(); }
};

struct OgenConfig {
    std::filesystem::path executable;          ///< absolute path to Ogen.exe (configuration, never request data)
    std::filesystem::path work_dir;            ///< application-owned; one subdirectory per call, removed afterwards
    std::chrono::milliseconds startup_timeout{30'000};
    std::chrono::milliseconds call_timeout{20'000};
    std::chrono::milliseconds total_timeout{90'000};
    std::size_t max_line_bytes{1u << 20};      ///< one response line
    std::size_t max_stl_bytes{64u << 20};
    std::string required_release{"1.1"};       ///< engineVersion must start with "<this>."
};

/// A line-oriented duplex connection to the child (or a test double).
class PaiChannel {
public:
    enum class Read { ok, timeout, closed, oversize };
    virtual ~PaiChannel() = default;
    virtual bool write_line(const std::string& line) = 0;                       ///< false if the peer is gone
    virtual Read read_line(std::string& out, std::chrono::milliseconds timeout) = 0;
    virtual void terminate() noexcept = 0;                                      ///< kill the peer and everything it started; idempotent
};

using ChannelFactory = std::function<std::unique_ptr<PaiChannel>(const std::filesystem::path& executable, const std::vector<std::string>& args,
                                                                 const std::filesystem::path& project_dir, std::size_t max_line_bytes, std::string& error)>;
/// The real thing: a hidden child process on Windows; elsewhere a factory that reports "unsupported platform".
[[nodiscard]] ChannelFactory process_channel_factory();

struct CadPartRequest {
    std::string name;                                             ///< bare identifier; also the exported file's name
    std::string document_json;                                    ///< an ogen-cad document (strict JSON, <= 256 KiB)
    std::vector<std::pair<std::string, std::string>> parameters;  ///< applied with cad.set_parameter after creation (name, expression)
};

struct CadReport {
    bool valid{false};
    double volume{0}, area{0};
    Vec3 bounds_min, bounds_max;                                  ///< in the document's unit
    int solids{0}, faces{0}, edges{0};
    std::string kernel, unit;
    double build_ms{0};
};

struct CadPartResult {
    OgenError error;
    std::vector<std::byte> stl;                                   ///< the exported STL (millimetres: OGEN's STL export unit), read by the adapter
    std::string document_json;                                    ///< the document as OGEN holds it after the parameter changes
    CadReport report;
    std::string engine_version;
    [[nodiscard]] bool ok() const noexcept { return error.ok(); }
};

class OgenAdapter {
public:
    explicit OgenAdapter(OgenConfig config, ChannelFactory factory = process_channel_factory()) : config_(std::move(config)), factory_(std::move(factory)) {}
    ~OgenAdapter() { cancel(); }
    /// An executable path is configured and names an existing regular file called Ogen / Ogen.exe.
    [[nodiscard]] bool available(std::string* why = nullptr) const;
    /// Blocking; call from a worker thread (OgenService does). Never throws.
    [[nodiscard]] CadPartResult build_part(const CadPartRequest& request);
    /// Kills the child of a call in progress (that call returns ogen.cancelled).
    void cancel() noexcept;
    [[nodiscard]] const OgenConfig& config() const noexcept { return config_; }

private:
    OgenConfig config_;
    ChannelFactory factory_;
    std::mutex mutex_;
    PaiChannel* active_{nullptr};
    std::atomic<bool> cancelled_{false};
    std::atomic<std::uint64_t> counter_{0};
};

struct OgenStatus {
    enum class State { not_configured, unavailable, available, busy, failed } state{State::not_configured};
    std::string detail, engine_version;
    std::uint64_t calls_ok{0}, calls_failed{0};
};

/// Runs OgenAdapter calls on one worker thread behind a bounded queue and reports health without ever spawning anything itself.
class OgenService {
public:
    static constexpr std::size_t kMaxQueue = 4;
    explicit OgenService(std::shared_ptr<OgenAdapter> adapter);
    ~OgenService();
    OgenService(const OgenService&) = delete;
    OgenService& operator=(const OgenService&) = delete;

    /// Queues a request. The future is already satisfied (with ogen.not_configured / ogen.unavailable / ogen.busy) when it cannot be run.
    [[nodiscard]] std::future<CadPartResult> submit(CadPartRequest request);
    [[nodiscard]] OgenStatus status() const;
    /// {"state": "not-configured|unavailable|available|busy|failed", "detail": ..., "engine": ..., "calls_ok": n, "calls_failed": n}
    [[nodiscard]] std::string status_json() const;

private:
    void run();
    std::shared_ptr<OgenAdapter> adapter_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    struct Job {
        CadPartRequest request;
        std::promise<CadPartResult> promise;
    };
    std::deque<Job> queue_;
    bool stop_{false}, running_{false};
    std::string last_error_, engine_version_;
    std::uint64_t ok_{0}, failed_{0};
    std::thread worker_;
};

/// Compact JSON text of a contracts node would need contracts here; the adapter only needs this one helper for the PAI document.
[[nodiscard]] bool valid_cad_name(std::string_view text) noexcept;

}  // namespace blackbox::geometry
