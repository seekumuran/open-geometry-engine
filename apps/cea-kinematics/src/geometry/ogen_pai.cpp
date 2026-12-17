#include "blackbox/geometry/ogen.hpp"

#include "blackbox/contracts/document.hpp"
#include "blackbox/geometry/library.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace blackbox::geometry {
namespace fs = std::filesystem;
namespace ct = blackbox::contracts;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

bool valid_cad_name(std::string_view t) noexcept { return valid_geometry_name(t); }

namespace {

OgenError oe(std::string code, std::string message) { return {std::move(code), std::move(message)}; }

std::string json_str(std::string_view s) {
    std::string o = "\"";
    for (const char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) continue;
                o += c;
        }
    }
    return o + "\"";
}

/// Compact (single-line) JSON of a parsed node: PAI is newline-delimited, so documents are re-serialized, never forwarded verbatim.
std::string node_json(const ct::Node& n) {
    switch (n.kind()) {
        case ct::NodeKind::null: return "null";
        case ct::NodeKind::boolean: return n.as_bool() ? "true" : "false";
        case ct::NodeKind::integer: return std::to_string(n.as_integer());
        case ct::NodeKind::floating: {
            char b[40];
            std::snprintf(b, sizeof b, "%.17g", n.as_float());
            std::string s = b;
            if (s.find_first_of(".eEn") == std::string::npos) s += ".0";   // keep it a float
            return s;
        }
        case ct::NodeKind::string: return json_str(n.as_string());
        case ct::NodeKind::sequence: {
            std::string o = "[";
            bool first = true;
            for (const ct::Node& i : n.items()) {
                if (!first) o += ',';
                first = false;
                o += node_json(i);
            }
            return o + "]";
        }
        case ct::NodeKind::mapping: {
            std::string o = "{";
            bool first = true;
            for (const ct::Member& m : n.members()) {
                if (!first) o += ',';
                first = false;
                o += json_str(m.key) + ":" + node_json(m.value);
            }
            return o + "}";
        }
    }
    return "null";
}

bool num(const ct::Node* n, double& out) {
    if (n == nullptr) return false;
    if (n->is(ct::NodeKind::integer)) out = static_cast<double>(n->as_integer());
    else if (n->is(ct::NodeKind::floating)) out = n->as_float();
    else return false;
    return std::isfinite(out);
}
bool str(const ct::Node* n, std::string& out) {
    if (n == nullptr || !n->is(ct::NodeKind::string)) return false;
    out = n->as_string();
    return true;
}

bool valid_param_name(std::string_view t) {
    if (t.empty() || t.size() > 64 || std::isdigit(static_cast<unsigned char>(t[0]))) return false;
    return std::all_of(t.begin(), t.end(), [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; });
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

/// One JSON-RPC 2.0 conversation with a child, with a deadline over the whole call.
class Rpc {
public:
    Rpc(PaiChannel& ch, Clock::time_point deadline, const std::atomic<bool>& cancelled) : ch_(ch), deadline_(deadline), cancelled_(cancelled) {}

    OgenError call(const std::string& method, const std::string& params_json, std::chrono::milliseconds step, ct::Node& result) {
        const std::int64_t id = next_++;
        const std::string line = "{\"jsonrpc\":\"2.0\",\"id\":" + std::to_string(id) + ",\"method\":" + json_str(method) + ",\"params\":" + params_json + "}";
        if (line.size() > 250'000) return oe("ogen.request", "request exceeds OGEN's 262144-byte limit");
        if (!ch_.write_line(line)) return cancelled_ ? oe("ogen.cancelled", "cancelled") : oe("ogen.crashed", "OGEN is not accepting input (it exited)");  // a cancel closes the pipe: that is not a crash
        for (;;) {
            if (cancelled_) return oe("ogen.cancelled", "cancelled");
            const auto now = Clock::now();
            if (now >= deadline_) return oe("ogen.timeout", "overall OGEN deadline exceeded during " + method);
            const auto wait = std::min<std::chrono::milliseconds>(step, std::chrono::duration_cast<std::chrono::milliseconds>(deadline_ - now));
            std::string reply;
            switch (ch_.read_line(reply, wait)) {
                case PaiChannel::Read::ok: break;
                case PaiChannel::Read::timeout: return oe("ogen.timeout", "no response to " + method + " within " + std::to_string(step.count()) + " ms");
                case PaiChannel::Read::closed: return oe(cancelled_ ? "ogen.cancelled" : "ogen.crashed", cancelled_ ? "cancelled" : "OGEN exited during " + method);
                case PaiChannel::Read::oversize: return oe("ogen.oversize", "a response line exceeded the size limit during " + method);
            }
            if (reply.empty()) continue;   // a blank line carries nothing
            ct::DocumentResult doc = ct::parse_json(reply);
            if (!doc.root || !doc.root->is(ct::NodeKind::mapping)) return oe("ogen.protocol", "malformed response to " + method + " (not a JSON object)");
            ct::Node root = std::move(*doc.root);
            std::string v;
            if (!str(root.find("jsonrpc"), v) || v != "2.0") return oe("ogen.protocol", "response is not JSON-RPC 2.0");
            const ct::Node* rid = root.find("id");
            if (rid == nullptr || !rid->is(ct::NodeKind::integer) || rid->as_integer() != id) return oe("ogen.protocol", "response id does not match the request");
            const ct::Node* res = root.find("result");
            const ct::Node* err = root.find("error");
            if ((res == nullptr) == (err == nullptr)) return oe("ogen.protocol", "response must carry exactly one of result / error");
            if (err != nullptr) {
                std::string msg = "no message";
                (void)str(err->find("message"), msg);
                if (msg.size() > 300) msg.resize(300);
                const ct::Node* code = err->find("code");
                return oe("ogen.rejected", method + ": " + msg + (code && code->is(ct::NodeKind::integer) ? " (" + std::to_string(code->as_integer()) + ")" : ""));
            }
            result = *res;
            return {};
        }
    }

private:
    PaiChannel& ch_;
    Clock::time_point deadline_;
    const std::atomic<bool>& cancelled_;
    std::int64_t next_{1};
};

/// Validates a cad.* report and extracts what the application uses.
OgenError read_report(const ct::Node& r, const std::string& what, CadReport& out, std::string* id_out) {
    if (!r.is(ct::NodeKind::mapping)) return oe("ogen.protocol", what + ": result is not an object");
    const ct::Node* ok = r.find("ok");
    if (ok == nullptr || !ok->is(ct::NodeKind::boolean)) return oe("ogen.protocol", what + ": missing ok flag");
    std::string error;
    (void)str(r.find("error"), error);
    if (!ok->as_bool()) return oe("ogen.rejected", what + ": the part did not build" + (error.empty() ? "" : ": " + error.substr(0, 200)));
    std::string id;
    if (!str(r.find("id"), id) || id.empty() || id.size() > 64) return oe("ogen.protocol", what + ": missing part id");
    if (id_out) *id_out = id;
    const ct::Node* valid = r.find("valid");
    if (valid == nullptr || !valid->is(ct::NodeKind::boolean)) return oe("ogen.protocol", what + ": missing valid flag");
    CadReport c;
    c.valid = valid->as_bool();
    double solids = 0, faces = 0, edges = 0;
    if (!num(r.find("volume"), c.volume) || !num(r.find("area"), c.area) || !num(r.find("solids"), solids) || !num(r.find("faces"), faces) || !num(r.find("edges"), edges))
        return oe("ogen.protocol", what + ": missing volume / area / counts");
    const auto vec = [&](const char* k, Vec3& v) {
        const ct::Node* n = r.find(k);
        if (n == nullptr || !n->is(ct::NodeKind::sequence) || n->items().size() != 3) return false;
        double a, b, d;
        if (!num(&n->items()[0], a) || !num(&n->items()[1], b) || !num(&n->items()[2], d)) return false;
        v = {a, b, d};
        return true;
    };
    if (!vec("boundsMin", c.bounds_min) || !vec("boundsMax", c.bounds_max)) return oe("ogen.protocol", what + ": missing bounds");
    (void)str(r.find("kernel"), c.kernel);
    (void)str(r.find("unit"), c.unit);
    (void)num(r.find("buildMilliseconds"), c.build_ms);
    c.solids = static_cast<int>(solids);
    c.faces = static_cast<int>(faces);
    c.edges = static_cast<int>(edges);
    if (!c.valid || !(c.volume > 0) || c.solids < 1) {
        std::string why;
        if (const ct::Node* f = r.find("features"); f && f->is(ct::NodeKind::sequence))
            for (const ct::Node& feat : f->items()) {
                std::string fe;
                if (str(feat.find("error"), fe) && !fe.empty()) {
                    why = fe.substr(0, 200);
                    break;
                }
            }
        return oe("ogen.rejected", what + ": the CAD part is empty or invalid (volume " + std::to_string(c.volume) + ", valid " + (c.valid ? "true" : "false") + ")" + (why.empty() ? "" : ": " + why));
    }
    out = c;
    return {};
}

struct ScopedActive {
    std::mutex& m;
    PaiChannel*& slot;
    ScopedActive(std::mutex& mu, PaiChannel*& s, PaiChannel* v) : m(mu), slot(s) {
        const std::lock_guard lock(m);
        slot = v;
    }
    ~ScopedActive() {
        const std::lock_guard lock(m);
        slot = nullptr;
    }
};

}  // namespace

bool OgenAdapter::available(std::string* why) const {
    const auto no = [&](const char* m) {
        if (why) *why = m;
        return false;
    };
    if (config_.executable.empty()) return no("no OGEN executable is configured");
    std::error_code ec;
    if (!config_.executable.is_absolute()) return no("the OGEN executable path must be absolute");
    if (!fs::is_regular_file(config_.executable, ec)) return no("the configured OGEN executable does not exist");
    const std::string name = lower(config_.executable.filename().string());
    if (name != "ogen.exe" && name != "ogen") return no("the configured file is not named Ogen / Ogen.exe");
    if (config_.work_dir.empty()) return no("no working directory is configured");
    return true;
}

void OgenAdapter::cancel() noexcept {
    cancelled_ = true;
    const std::lock_guard lock(mutex_);
    if (active_ != nullptr) active_->terminate();
}

CadPartResult OgenAdapter::build_part(const CadPartRequest& req) {
    CadPartResult out;
    const auto fail = [&out](OgenError e) {
        out.error = std::move(e);
        out.stl.clear();
        return out;
    };
    try {
        // ---- the request is validated before anything is launched
        if (!valid_cad_name(req.name)) return fail(oe("ogen.request", "part name must be a bare identifier ([A-Za-z0-9_-]{1,64})"));
        if (req.document_json.empty() || req.document_json.size() > 256 * 1024) return fail(oe("ogen.request", "document must be 1 byte to 256 KiB of JSON"));
        if (req.parameters.size() > 32) return fail(oe("ogen.request", "at most 32 parameters"));
        for (const auto& [k, v] : req.parameters)
            if (!valid_param_name(k) || v.size() > 256 || v.empty() || std::any_of(v.begin(), v.end(), [](char c) { return static_cast<unsigned char>(c) < 0x20; }))
                return fail(oe("ogen.request", "invalid parameter '" + k + "'"));
        ct::DocumentResult doc = ct::parse_json(req.document_json);
        if (!doc.root || !doc.root->is(ct::NodeKind::mapping)) return fail(oe("ogen.request", "document is not a JSON object"));
        const std::string document_line = node_json(*doc.root);
        std::string why;
        if (!available(&why)) return fail(oe(config_.executable.empty() ? "ogen.not_configured" : "ogen.unavailable", why));

        // ---- an application-owned project directory for this call
        cancelled_ = false;
        std::error_code ec;
        fs::create_directories(config_.work_dir, ec);
        const fs::path project = config_.work_dir / ("call-" + std::to_string(counter_++));
        fs::remove_all(project, ec);
        fs::create_directories(project / "assets", ec);
        fs::create_directories(project / "scenes", ec);
        if (ec) return fail(oe("ogen.unavailable", "cannot create the working directory"));
        struct Cleanup {
            fs::path p;
            ~Cleanup() {
                std::error_code e;
                fs::remove_all(p, e);
            }
        } cleanup{project};

        std::string cerr;
        std::unique_ptr<PaiChannel> ch = factory_(config_.executable, {"--pai", "--pai-write", "--hidden", "--project", project.string()}, project, config_.max_line_bytes, cerr);
        if (!ch) return fail(oe("ogen.unavailable", cerr.empty() ? "OGEN could not be started" : cerr));
        const ScopedActive active(mutex_, active_, ch.get());
        struct Reaper {
            PaiChannel& c;
            ~Reaper() { c.terminate(); }
        } reaper{*ch};

        const auto deadline = Clock::now() + config_.total_timeout;
        Rpc rpc(*ch, deadline, cancelled_);
        ct::Node res;

        // ---- initialize: identity, protocol and version are verified before anything is sent that matters
        if (auto e = rpc.call("initialize", "{}", config_.startup_timeout, res); !e.ok()) return fail(e);
        std::string engine, version, protocol, protocol_version;
        if (!res.is(ct::NodeKind::mapping) || !str(res.find("engine"), engine) || !str(res.find("engineVersion"), version) || !str(res.find("protocol"), protocol) || !str(res.find("protocolVersion"), protocol_version))
            return fail(oe("ogen.protocol", "initialize did not identify the engine"));
        if (engine != "OGEN" || protocol != "ogen-pai" || protocol_version != "1.0") return fail(oe("ogen.version", "not an OGEN PAI 1.0 peer (" + engine + " / " + protocol + " " + protocol_version + ")"));
        if (version.rfind(config_.required_release + ".", 0) != 0) return fail(oe("ogen.version", "OGEN " + version + " is not in the verified " + config_.required_release + ".x line"));
        out.engine_version = version;
        const ct::Node* methods = res.find("methods");
        if (methods == nullptr || !methods->is(ct::NodeKind::sequence)) return fail(oe("ogen.protocol", "initialize listed no methods"));
        for (const char* need : {"cad.create", "cad.get", "cad.set_parameter", "cad.export"})
            if (std::none_of(methods->items().begin(), methods->items().end(), [&](const ct::Node& m) { return m.is(ct::NodeKind::string) && m.as_string() == need; }))
                return fail(oe("ogen.version", std::string("this OGEN does not offer ") + need));

        // ---- create, parameters, document, export
        std::string id;
        if (auto e = rpc.call("cad.create", "{\"name\":" + json_str(req.name) + ",\"document\":" + document_line + "}", config_.call_timeout, res); !e.ok()) return fail(e);
        if (auto e = read_report(res, "cad.create", out.report, &id); !e.ok()) return fail(e);
        for (const auto& [k, v] : req.parameters) {
            if (auto e = rpc.call("cad.set_parameter", "{\"id\":" + json_str(id) + ",\"parameter\":" + json_str(k) + ",\"expression\":" + json_str(v) + "}", config_.call_timeout, res); !e.ok()) return fail(e);
            if (auto e = read_report(res, "cad.set_parameter " + k, out.report, nullptr); !e.ok()) return fail(e);
        }
        if (auto e = rpc.call("cad.get", "{\"id\":" + json_str(id) + ",\"document\":true}", config_.call_timeout, res); !e.ok()) return fail(e);
        if (auto e = read_report(res, "cad.get", out.report, nullptr); !e.ok()) return fail(e);
        if (const ct::Node* d = res.find("document"); d != nullptr && d->is(ct::NodeKind::mapping)) out.document_json = node_json(*d);
        else return fail(oe("ogen.protocol", "cad.get returned no document"));
        if (auto e = rpc.call("cad.export", "{\"id\":" + json_str(id) + ",\"format\":\"stl\"}", config_.call_timeout, res); !e.ok()) return fail(e);
        std::string reported;
        if (!res.is(ct::NodeKind::mapping) || !str(res.find("path"), reported)) return fail(oe("ogen.protocol", "cad.export returned no path"));

        // The file is read from the one place this adapter chose; the path OGEN reports must be that place (it is a cross-check, never a source).
        const fs::path expected = project / "assets" / "exports" / (req.name + ".stl");
        std::error_code ec2;
        if (lower(fs::weakly_canonical(fs::path(reported), ec2).generic_string()) != lower(fs::weakly_canonical(expected, ec2).generic_string()))
            return fail(oe("ogen.export", "OGEN reported an unexpected export location"));
        const auto size = fs::file_size(expected, ec2);
        if (ec2 || size == 0) return fail(oe("ogen.export", "the exported STL is missing or empty"));
        if (size > config_.max_stl_bytes) return fail(oe("ogen.oversize", "the exported STL exceeds the size limit"));
        out.stl.resize(static_cast<std::size_t>(size));
        std::ifstream f(expected, std::ios::binary);
        if (!f.read(reinterpret_cast<char*>(out.stl.data()), static_cast<std::streamsize>(size))) return fail(oe("ogen.export", "the exported STL could not be read"));
        return out;
    } catch (const std::exception& e) {
        return fail(oe("ogen.protocol", std::string("internal error: ") + e.what()));
    }
}

// --- OgenService -------------------------------------------------------------------------------------------------------------------
OgenService::OgenService(std::shared_ptr<OgenAdapter> adapter) : adapter_(std::move(adapter)) { worker_ = std::thread([this] { run(); }); }

OgenService::~OgenService() {
    {
        const std::lock_guard lock(mutex_);
        stop_ = true;
    }
    adapter_->cancel();
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    for (Job& j : queue_) {
        CadPartResult r;
        r.error = oe("ogen.cancelled", "the service is shutting down");
        j.promise.set_value(std::move(r));
    }
}

std::future<CadPartResult> OgenService::submit(CadPartRequest request) {
    Job job{std::move(request), {}};
    std::future<CadPartResult> fut = job.promise.get_future();
    std::string why;
    if (!adapter_->available(&why)) {
        CadPartResult r;
        r.error = oe(adapter_->config().executable.empty() ? "ogen.not_configured" : "ogen.unavailable", why);
        job.promise.set_value(std::move(r));
        return fut;
    }
    {
        const std::lock_guard lock(mutex_);
        if (stop_ || queue_.size() >= kMaxQueue) {
            CadPartResult r;
            r.error = oe(stop_ ? "ogen.cancelled" : "ogen.busy", stop_ ? "the service is shutting down" : "too many OGEN requests are queued (limit " + std::to_string(kMaxQueue) + ")");
            job.promise.set_value(std::move(r));
            return fut;
        }
        queue_.push_back(std::move(job));
    }
    cv_.notify_one();
    return fut;
}

void OgenService::run() {
    for (;;) {
        Job job;
        {
            std::unique_lock lock(mutex_);
            cv_.wait(lock, [&] { return stop_ || !queue_.empty(); });
            if (stop_) return;
            job = std::move(queue_.front());
            queue_.pop_front();
            running_ = true;
        }
        CadPartResult r = adapter_->build_part(job.request);
        {
            const std::lock_guard lock(mutex_);
            running_ = false;
            if (r.ok()) {
                ++ok_;
                engine_version_ = r.engine_version;
                last_error_.clear();
            } else {
                ++failed_;
                last_error_ = r.error.code + ": " + r.error.message;
            }
        }
        job.promise.set_value(std::move(r));
    }
}

OgenStatus OgenService::status() const {
    OgenStatus s;
    std::string why;
    const bool avail = adapter_->available(&why);
    const std::lock_guard lock(mutex_);
    s.calls_ok = ok_;
    s.calls_failed = failed_;
    s.engine_version = engine_version_;
    if (adapter_->config().executable.empty()) {
        s.state = OgenStatus::State::not_configured;
        s.detail = "no OGEN executable configured";
    } else if (!avail) {
        s.state = OgenStatus::State::unavailable;
        s.detail = why;
    } else if (running_) {
        s.state = OgenStatus::State::busy;
        s.detail = "building a CAD part";
    } else if (!last_error_.empty()) {
        s.state = OgenStatus::State::failed;
        s.detail = "last call failed: " + last_error_;
    } else {
        s.state = OgenStatus::State::available;
        s.detail = "executable present; OGEN is started per request and is not running now";
    }
    return s;
}

std::string OgenService::status_json() const {
    const OgenStatus s = status();
    const char* state = "not-configured";
    switch (s.state) {
        case OgenStatus::State::not_configured: state = "not-configured"; break;
        case OgenStatus::State::unavailable: state = "unavailable"; break;
        case OgenStatus::State::available: state = "available"; break;
        case OgenStatus::State::busy: state = "busy"; break;
        case OgenStatus::State::failed: state = "failed"; break;
    }
    return std::string("{\"state\":\"") + state + "\",\"detail\":" + json_str(s.detail) + ",\"engine\":" + json_str(s.engine_version) + ",\"calls_ok\":" + std::to_string(s.calls_ok) +
           ",\"calls_failed\":" + std::to_string(s.calls_failed) + "}";
}

}  // namespace blackbox::geometry
