// The OGEN PAI adapter: request validation, protocol validation, deadlines, crashes, cancellation, the bounded service, the real process
// channel (against a fake Ogen.exe), and - when CEA_OGEN_EXE names a real OGEN 1.1.0 - the real thing. Waits are condition-variable
// deadlines with small, explicit bounds; nothing asserts on elapsed sleeps.

#include "blackbox/contracts/document.hpp"
#include "blackbox/geometry/ogen.hpp"
#include "geometry_test_support.hpp"

#include <future>
#include <thread>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace blackbox::geometry {
using namespace testing;
using namespace std::chrono_literals;

#ifndef CEA_GEOMETRY_FIXTURES
#define CEA_GEOMETRY_FIXTURES "."
#endif

namespace {

const std::string kDoc = R"({"format":"ogen-cad","version":1,"unit":"m","parameters":[{"name":"w","expression":"4"}],"features":[]})";

/// What the peer saw; shared so tests can inspect it after the adapter has destroyed the channel.
struct Record {
    std::vector<std::string> methods, lines;
    std::string name{"part"};
    bool bad_request{false}, terminated{false};
    fs::path project;
};

/// A scripted PAI peer. `responder` sees each request and may push replies, kill the peer, or stay silent.
class FakeChannel final : public PaiChannel {
public:
    struct Request {
        std::int64_t id{0};
        std::string method, line;
    };
    using Responder = std::function<void(FakeChannel&, const Request&)>;
    FakeChannel(Responder r, std::shared_ptr<Record> rec) : rec(std::move(rec)), responder_(std::move(r)) {}

    bool write_line(const std::string& line) override {
        if (dead_) return false;
        Request req;
        req.line = line;
        auto doc = contracts::parse_json(line);
        if (!doc.root) {
            rec->bad_request = true;
        } else {
            if (const auto* id = doc.root->find("id")) req.id = id->as_integer();
            if (const auto* m = doc.root->find("method")) req.method = m->as_string();
            if (const auto* p = doc.root->find("params"); p && p->find("name")) rec->name = p->find("name")->as_string();
        }
        if (line.find('\n') != std::string::npos) rec->bad_request = true;
        rec->methods.push_back(req.method);
        rec->lines.push_back(line);
        responder_(*this, req);
        return !dead_;
    }
    Read read_line(std::string& out, std::chrono::milliseconds timeout) override {
        std::unique_lock lock(m_);
        cv_.wait_for(lock, timeout, [&] { return !q_.empty() || dead_ || oversize_; });
        if (!q_.empty()) {
            out = std::move(q_.front());
            q_.pop_front();
            return Read::ok;
        }
        if (oversize_) return Read::oversize;
        if (dead_) return Read::closed;
        return Read::timeout;
    }
    void terminate() noexcept override {
        const std::lock_guard lock(m_);
        dead_ = true;
        rec->terminated = true;
        cv_.notify_all();
    }
    void push(std::string line) {
        const std::lock_guard lock(m_);
        q_.push_back(std::move(line));
        cv_.notify_all();
    }
    void crash() {   // the peer dies: pending output is still readable, then the stream is closed
        const std::lock_guard lock(m_);
        dead_ = true;
        cv_.notify_all();
    }
    void flood() {
        const std::lock_guard lock(m_);
        oversize_ = true;
        cv_.notify_all();
    }
    const fs::path& project() const { return rec->project; }
    std::shared_ptr<Record> rec;

private:
    Responder responder_;
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<std::string> q_;
    bool dead_{false}, oversize_{false};
};

std::string reply(std::int64_t id, const std::string& result) { return "{\"jsonrpc\":\"2.0\",\"id\":" + std::to_string(id) + ",\"result\":" + result + "}"; }
std::string init_result(const std::string& version = "1.1.0", const std::string& engine = "OGEN", const std::string& proto = "ogen-pai", const std::string& pv = "1.0") {
    return "{\"engine\":\"" + engine + "\",\"engineVersion\":\"" + version + "\",\"protocol\":\"" + proto + "\",\"protocolVersion\":\"" + pv +
           "\",\"methods\":[\"cad.create\",\"cad.export\",\"cad.get\",\"cad.set_parameter\",\"initialize\"]}";
}
std::string report(bool with_doc = false, const std::string& ok = "true", const std::string& valid = "true", const std::string& volume = "7.256637061") {
    std::string r = "{\"area\":38.28,\"bodies\":2,\"boundsMax\":[6,2.4,3],\"boundsMin\":[-3.4,-3,0],\"buildMilliseconds\":1.5,\"edges\":15,\"error\":\"\",\"faces\":9,";
    if (with_doc) r += "\"document\":{\"format\":\"ogen-cad\",\"version\":1,\"unit\":\"m\",\"parameters\":[{\"name\":\"w\",\"expression\":\"5\"}],\"features\":[]},";
    return r + "\"id\":\"part1\",\"kernel\":\"Fake\",\"ok\":" + ok + ",\"solids\":2,\"unit\":\"m\",\"valid\":" + valid + ",\"volume\":" + volume + "}";
}

void write_stl(const fs::path& p) {
    fs::create_directories(p.parent_path());
    const auto b = binary_stl(box_soup(0, 0, 0, 1000, 1000, 1000));
    std::ofstream f(p, std::ios::binary);
    f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
}

/// The well-behaved OGEN. `tweak` may replace a reply (given the method) or return false to say nothing.
FakeChannel::Responder good(std::function<std::optional<std::string>(FakeChannel&, const FakeChannel::Request&, std::string)> tweak = {}) {
    return [tweak](FakeChannel& c, const FakeChannel::Request& r) {
        std::string out;
        if (r.method == "initialize") out = reply(r.id, init_result());
        else if (r.method == "cad.create" || r.method == "cad.set_parameter") out = reply(r.id, report());
        else if (r.method == "cad.get") out = reply(r.id, report(true));
        else if (r.method == "cad.export") {
            const fs::path p = c.project() / "assets" / "exports" / (c.rec->name + ".stl");
            write_stl(p);
            out = reply(r.id, "{\"path\":\"" + p.generic_string() + "\",\"status\":\"exported\"}");
        }
        if (tweak) {
            const auto t = tweak(c, r, out);
            if (!t) return;
            out = *t;
        }
        if (!out.empty()) c.push(out);
    };
}

struct Harness {
    TempDir dir;
    fs::path exe = dir.path / "Ogen.exe";
    std::vector<std::shared_ptr<Record>> channels;
    int created{0};
    FakeChannel::Responder responder = good();
    OgenConfig config() {
        std::ofstream(exe) << "stub";
        OgenConfig c;
        c.executable = exe;
        c.work_dir = dir.path / "work";
        c.startup_timeout = 300ms;
        c.call_timeout = 300ms;
        c.total_timeout = 5s;
        return c;
    }
    ChannelFactory factory() {
        return [this](const fs::path&, const std::vector<std::string>& args, const fs::path& project, std::size_t, std::string&) -> std::unique_ptr<PaiChannel> {
            ++created;
            EXPECT_EQ(args, (std::vector<std::string>{"--pai", "--pai-write", "--hidden", "--project", project.string()}));
            auto rec = std::make_shared<Record>();
            rec->project = project;
            channels.push_back(rec);
            auto ch = std::make_unique<FakeChannel>(responder, rec);
            return ch;
        };
    }
    std::unique_ptr<OgenAdapter> adapter() { return std::make_unique<OgenAdapter>(config(), factory()); }
};

CadPartRequest request(const std::string& name = "walls") {
    CadPartRequest r;
    r.name = name;
    r.document_json = kDoc;
    return r;
}

}  // namespace

TEST(OgenAdapter, ABuildRunsTheDocumentedPaiSequenceAndReturnsTheExportedGeometry) {
    Harness h;
    auto a = h.adapter();
    CadPartRequest req = request();
    req.parameters = {{"w", "5"}, {"height_2", "3.5 * w"}};
    const CadPartResult r = a->build_part(req);
    ASSERT_TRUE(r.ok()) << r.error.code << ": " << r.error.message;
    ASSERT_EQ(h.created, 1);
    Record& c = *h.channels[0];
    EXPECT_EQ(c.methods, (std::vector<std::string>{"initialize", "cad.create", "cad.set_parameter", "cad.set_parameter", "cad.get", "cad.export"}));
    EXPECT_FALSE(c.bad_request);                                   // every request was one line of valid JSON
    for (std::size_t i = 0; i < c.lines.size(); ++i) {
        EXPECT_NE(c.lines[i].find("\"jsonrpc\":\"2.0\""), std::string::npos);
        EXPECT_NE(c.lines[i].find("\"id\":" + std::to_string(i + 1)), std::string::npos);   // ids 1, 2, 3 ...
    }
    EXPECT_NE(c.lines[2].find("\"parameter\":\"w\""), std::string::npos);
    EXPECT_NE(c.lines[3].find("\"expression\":\"3.5 * w\""), std::string::npos);
    EXPECT_NE(c.lines[5].find("\"format\":\"stl\""), std::string::npos);
    EXPECT_TRUE(c.terminated);                                     // nothing is left running
    EXPECT_FALSE(fs::exists(c.project));                            // and the project directory is gone
    EXPECT_EQ(r.engine_version, "1.1.0");
    EXPECT_TRUE(r.report.valid);
    EXPECT_NEAR(r.report.volume, 7.256637061, 1e-9);
    EXPECT_EQ(r.report.solids, 2);
    EXPECT_EQ(r.report.bounds_max.x, 6.0);
    EXPECT_EQ(r.report.kernel, "Fake");
    EXPECT_NE(r.document_json.find("\"format\":\"ogen-cad\""), std::string::npos);
    EXPECT_EQ(r.document_json.find('\n'), std::string::npos);
    // the export is millimetre STL: the library reads it with the declared unit and frame
    const MeshResult mesh = read_stl(r.stl, [] { StlOptions o; o.unit = Unit::millimetre; o.frame = SourceFrame::z_up; return o; }());
    ASSERT_TRUE(mesh.ok()) << mesh.error.message;
    EXPECT_NEAR(mesh.mesh->bounds().hi.x, 1.0, 1e-6);
    // a pretty-printed multi-line document is accepted and sent on one line
    CadPartRequest pretty = request();
    pretty.document_json = "{\n  \"format\": \"ogen-cad\",\n  \"version\": 1,\n  \"unit\": \"m\"\n}\n";
    ASSERT_TRUE(a->build_part(pretty).ok());
    EXPECT_FALSE(h.channels[1]->bad_request);
}

TEST(OgenAdapter, InvalidRequestsAreRefusedBeforeAnythingIsLaunched) {
    Harness h;
    auto a = h.adapter();
    const auto code = [&](CadPartRequest r) { return a->build_part(r).error.code; };
    for (const char* name : {"../x", "a b", "", "a/b", "..", "x.stl", "x\n"}) {
        CadPartRequest r = request();
        r.name = name;
        EXPECT_EQ(code(r), "ogen.request") << "[" << name << "]";
    }
    CadPartRequest r = request();
    r.name = std::string(65, 'a');
    EXPECT_EQ(code(r), "ogen.request");
    for (const std::string& doc : {std::string(), std::string("not json"), std::string("[1,2]"), std::string("42"), std::string("{\"a\":"), std::string(300 * 1024, ' ') + kDoc}) {
        CadPartRequest d = request();
        d.document_json = doc;
        EXPECT_EQ(code(d), "ogen.request") << doc.substr(0, 20);
    }
    for (const auto& bad : std::vector<std::pair<std::string, std::string>>{{"1x", "5"}, {"a-b", "5"}, {"", "5"}, {"a b", "5"}, {"w", ""}, {"w", std::string(300, '1')}, {"w", "5\n6"}, {"w", std::string("5\0x", 3)}}) {
        CadPartRequest p = request();
        p.parameters = {bad};
        EXPECT_EQ(code(p), "ogen.request") << "param " << bad.first;
    }
    CadPartRequest many = request();
    for (int i = 0; i < 33; ++i) many.parameters.emplace_back("p" + std::to_string(i), "1");
    EXPECT_EQ(code(many), "ogen.request");
    EXPECT_EQ(h.created, 0);                                       // none of those started a process
}

TEST(OgenAdapter, MissingOrUnsuitableOgenIsReportedNotTried) {
    TempDir dir;
    int created = 0;
    const ChannelFactory counting = [&](const fs::path&, const std::vector<std::string>&, const fs::path&, std::size_t, std::string&) -> std::unique_ptr<PaiChannel> { ++created; return nullptr; };
    OgenConfig cfg;
    cfg.work_dir = dir.path / "work";
    EXPECT_EQ(OgenAdapter(cfg, counting).build_part(request()).error.code, "ogen.not_configured");
    cfg.executable = dir.path / "Ogen.exe";                          // does not exist
    EXPECT_EQ(OgenAdapter(cfg, counting).build_part(request()).error.code, "ogen.unavailable");
    cfg.executable = "Ogen.exe";                                      // relative
    EXPECT_EQ(OgenAdapter(cfg, counting).build_part(request()).error.code, "ogen.unavailable");
    std::ofstream(dir.path / "notepad.exe") << "x";
    cfg.executable = dir.path / "notepad.exe";                        // exists, but is not OGEN by name
    EXPECT_EQ(OgenAdapter(cfg, counting).build_part(request()).error.code, "ogen.unavailable");
    cfg.executable = dir.path;                                        // a directory
    EXPECT_EQ(OgenAdapter(cfg, counting).build_part(request()).error.code, "ogen.unavailable");
    std::ofstream(dir.path / "Ogen.exe") << "x";
    cfg.executable = dir.path / "Ogen.exe";
    const auto failing = [&](const fs::path&, const std::vector<std::string>&, const fs::path&, std::size_t, std::string& e) -> std::unique_ptr<PaiChannel> { e = "cannot start OGEN (test)"; return nullptr; };
    const CadPartResult r = OgenAdapter(cfg, failing).build_part(request());
    EXPECT_EQ(r.error.code, "ogen.unavailable");
    EXPECT_NE(r.error.message.find("test"), std::string::npos);
    EXPECT_EQ(created, 0);
    EXPECT_TRUE(r.stl.empty());
    std::string why;
    EXPECT_FALSE(OgenAdapter(OgenConfig{}).available(&why));
    EXPECT_FALSE(why.empty());
}

TEST(OgenAdapter, AHungPeerIsTimedOutAndKilledAtEveryStep) {
    for (const char* hang_at : {"initialize", "cad.create", "cad.set_parameter", "cad.get", "cad.export"}) {
        Harness h;
        const std::string target = hang_at;
        h.responder = good([&](FakeChannel&, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> { if (r.method == target) return std::nullopt; return out; });
        auto a = h.adapter();
        CadPartRequest req = request();
        req.parameters = {{"w", "5"}};
        const CadPartResult r = a->build_part(req);
        EXPECT_EQ(r.error.code, "ogen.timeout") << hang_at;
        EXPECT_TRUE(h.channels.at(0)->terminated) << hang_at;
        EXPECT_TRUE(r.stl.empty());
        EXPECT_FALSE(fs::exists(h.channels[0]->project));
    }
    // the overall deadline bounds a peer that answers, but too slowly in total
    Harness h;
    OgenConfig cfg = h.config();
    cfg.total_timeout = 0ms;
    OgenAdapter a(cfg, h.factory());
    EXPECT_EQ(a.build_part(request()).error.code, "ogen.timeout");
}

TEST(OgenAdapter, ACrashAtAnyPointIsReportedAndCleanedUp) {
    for (const char* die_at : {"initialize", "cad.create", "cad.get", "cad.export"}) {
        Harness h;
        const std::string target = die_at;
        h.responder = good([&](FakeChannel& c, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> { if (r.method == target) { c.crash(); return std::nullopt; } return out; });
        auto a = h.adapter();
        const CadPartResult r = a->build_part(request());
        EXPECT_EQ(r.error.code, "ogen.crashed") << die_at;
        EXPECT_TRUE(h.channels.at(0)->terminated);
        EXPECT_TRUE(r.stl.empty());
    }
    // the peer is already gone when we write
    Harness g;
    g.responder = [](FakeChannel& c, const FakeChannel::Request&) { c.crash(); };
    EXPECT_EQ(g.adapter()->build_part(request()).error.code, "ogen.crashed");
}

TEST(OgenAdapter, MalformedAndLyingResponsesAreRefused) {
    struct Case {
        const char* method;
        std::function<std::string(const FakeChannel::Request&)> response;
        const char* code;
        const char* why;
    };
    const auto rpc = [](const FakeChannel::Request& r, const std::string& body) { return "{\"jsonrpc\":\"2.0\",\"id\":" + std::to_string(r.id) + "," + body + "}"; };
    const std::vector<Case> cases = {
        {"initialize", [](const FakeChannel::Request&) { return std::string("this is not json"); }, "ogen.protocol", "not JSON"},
        {"initialize", [](const FakeChannel::Request&) { return std::string("[1,2,3]"); }, "ogen.protocol", "not an object"},
        {"initialize", [](const FakeChannel::Request&) { return std::string("{\"jsonrpc\":\"2.0\",\"id\":1,\"result\":"); }, "ogen.protocol", "truncated JSON"},
        {"initialize", [&](const FakeChannel::Request& r) { return "{\"jsonrpc\":\"1.0\",\"id\":" + std::to_string(r.id) + ",\"result\":{}}"; }, "ogen.protocol", "wrong jsonrpc"},
        {"initialize", [](const FakeChannel::Request&) { return reply(77, init_result()); }, "ogen.protocol", "wrong id"},
        {"initialize", [](const FakeChannel::Request&) { return std::string("{\"jsonrpc\":\"2.0\",\"result\":{}}"); }, "ogen.protocol", "no id"},
        {"initialize", [&](const FakeChannel::Request& r) { return rpc(r, "\"result\":{},\"error\":{\"code\":1,\"message\":\"x\"}"); }, "ogen.protocol", "result and error"},
        {"initialize", [&](const FakeChannel::Request& r) { return rpc(r, "\"nothing\":1"); }, "ogen.protocol", "neither result nor error"},
        {"initialize", [&](const FakeChannel::Request& r) { return rpc(r, "\"error\":{\"code\":-32601,\"message\":\"no such method\"}"); }, "ogen.rejected", "JSON-RPC error"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, "{}"); }, "ogen.protocol", "does not identify itself"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("1.1.0", "NotOGEN")); }, "ogen.version", "other engine"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("1.1.0", "OGEN", "other-protocol")); }, "ogen.version", "other protocol"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("1.1.0", "OGEN", "ogen-pai", "2.0")); }, "ogen.version", "other protocol version"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("2.0.0")); }, "ogen.version", "unverified release line"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("1.10.0")); }, "ogen.version", "1.10 is not 1.1.x"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, init_result("1.0.9")); }, "ogen.version", "older release"},
        {"initialize", [](const FakeChannel::Request& r) { return reply(r.id, "{\"engine\":\"OGEN\",\"engineVersion\":\"1.1.0\",\"protocol\":\"ogen-pai\",\"protocolVersion\":\"1.0\",\"methods\":[\"initialize\"]}"); }, "ogen.version", "lacks cad methods"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, report(false, "false")); }, "ogen.rejected", "ok false"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, report(false, "true", "false")); }, "ogen.rejected", "invalid solid"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, report(false, "true", "true", "0")); }, "ogen.rejected", "empty part"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, "{\"ok\":true,\"id\":\"p\",\"valid\":true,\"volume\":1,\"area\":1,\"solids\":1,\"faces\":1,\"edges\":1}"); }, "ogen.protocol", "no bounds"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, "{\"ok\":\"yes\"}"); }, "ogen.protocol", "ok is not a boolean"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, report().replace(report().find("\"volume\":7.256637061"), 20, "\"volume\":\"big\"")); }, "ogen.protocol", "volume is not a number"},
        {"cad.create", [](const FakeChannel::Request& r) { return reply(r.id, "[]"); }, "ogen.protocol", "result is not an object"},
        {"cad.get", [](const FakeChannel::Request& r) { return reply(r.id, report(false)); }, "ogen.protocol", "no document"},
        {"cad.export", [](const FakeChannel::Request& r) { return reply(r.id, "{\"status\":\"exported\"}"); }, "ogen.protocol", "no path"},
        {"cad.export", [](const FakeChannel::Request& r) { return reply(r.id, "{\"path\":\"C:/Windows/System32/drivers/etc/hosts\"}"); }, "ogen.export", "path somewhere else"},
        {"cad.export", [](const FakeChannel::Request& r) { return reply(r.id, "{\"path\":\"../../secrets.stl\"}"); }, "ogen.export", "path traversal"},
    };
    for (const Case& c : cases) {
        Harness h;
        const std::string method = c.method;
        h.responder = good([&](FakeChannel&, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> { return r.method == method ? c.response(r) : out; });
        auto a = h.adapter();
        const CadPartResult r = a->build_part(request());
        EXPECT_EQ(r.error.code, c.code) << c.why << ": " << r.error.message;
        EXPECT_TRUE(r.stl.empty()) << c.why;
        EXPECT_TRUE(h.channels.at(0)->terminated) << c.why;
    }
    // the JSON-RPC error message is carried (truncated), so the user sees OGEN's reason
    Harness h;
    h.responder = good([&](FakeChannel&, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> {
        return r.method == "cad.create" ? "{\"jsonrpc\":\"2.0\",\"id\":" + std::to_string(r.id) + ",\"error\":{\"code\":-32602,\"message\":\"CAD document: unknown feature type 'Box'\"}}" : out;
    });
    const auto err = h.adapter()->build_part(request()).error;
    EXPECT_EQ(err.code, "ogen.rejected");
    EXPECT_NE(err.message.find("unknown feature type"), std::string::npos);
}

TEST(OgenAdapter, OversizedOutputIsRefusedWithoutReadingIt) {
    Harness h;
    h.responder = [](FakeChannel& c, const FakeChannel::Request&) { c.flood(); };
    EXPECT_EQ(h.adapter()->build_part(request()).error.code, "ogen.oversize");
    // an STL larger than the configured limit
    Harness g;
    OgenConfig cfg = g.config();
    cfg.max_stl_bytes = 100;
    OgenAdapter a(cfg, g.factory());
    EXPECT_EQ(a.build_part(request()).error.code, "ogen.oversize");
    // an exported file that is empty
    Harness e;
    e.responder = good([&](FakeChannel& c, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> {
        if (r.method == "cad.export") { fs::create_directories(c.project() / "assets" / "exports"); std::ofstream(c.project() / "assets" / "exports" / (c.rec->name + ".stl")).close(); }
        return out;
    });
    EXPECT_EQ(e.adapter()->build_part(request()).error.code, "ogen.export");
}

TEST(OgenAdapter, CancellationStopsACallInProgressPromptly) {
    Harness h;
    std::promise<void> reached;
    std::once_flag once;
    h.responder = good([&](FakeChannel&, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> {
        if (r.method == "cad.create") {
            std::call_once(once, [&] { reached.set_value(); });
            return std::nullopt;                                       // never answers
        }
        return out;
    });
    OgenConfig cfg = h.config();
    cfg.call_timeout = 30s;                                           // far longer than the test: only cancel() can end this
    cfg.total_timeout = 60s;
    OgenAdapter a(cfg, h.factory());
    auto fut = std::async(std::launch::async, [&] { return a.build_part(request()); });
    ASSERT_EQ(reached.get_future().wait_for(10s), std::future_status::ready);
    a.cancel();
    ASSERT_EQ(fut.wait_for(10s), std::future_status::ready);
    const CadPartResult r = fut.get();
    EXPECT_EQ(r.error.code, "ogen.cancelled");
    EXPECT_TRUE(h.channels.at(0)->terminated);
}

// --- the service: one worker, a bounded queue, honest status ------------------------------------------------------------------------
TEST(OgenService, QueuesBoundedlyReportsStatusAndRecovers) {
    Harness h;
    std::promise<void> started;
    std::promise<void> release;
    std::shared_future<void> release_f = release.get_future().share();
    std::once_flag once;
    h.responder = good([&](FakeChannel& c, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> {
        if (r.method == "cad.create") {
            std::call_once(once, [&] { started.set_value(); release_f.wait(); });   // the first job blocks the single worker
            if (c.rec->name == "q0") return reply(r.id, report(false, "false"));   // scripted: the first queued job fails
        }
        return out;
    });
    auto adapter = std::make_shared<OgenAdapter>(h.config(), h.factory());
    OgenService svc(adapter);
    EXPECT_EQ(svc.status().state, OgenStatus::State::available);
    EXPECT_NE(svc.status_json().find("\"state\":\"available\""), std::string::npos);
    EXPECT_NE(svc.status().detail.find("not running"), std::string::npos);    // availability is never presented as "running"
    auto first = svc.submit(request("a"));
    ASSERT_EQ(started.get_future().wait_for(10s), std::future_status::ready);
    EXPECT_EQ(svc.status().state, OgenStatus::State::busy);
    std::vector<std::future<CadPartResult>> queued;
    for (std::size_t i = 0; i < OgenService::kMaxQueue; ++i) queued.push_back(svc.submit(request("q" + std::to_string(i))));
    auto overflow = svc.submit(request("over"));                              // the queue is bounded: the fifth waiting request is refused at once
    ASSERT_EQ(overflow.wait_for(0ms), std::future_status::ready);
    EXPECT_EQ(overflow.get().error.code, "ogen.busy");
    release.set_value();
    EXPECT_TRUE(first.get().ok());
    // the next queued job fails (scripted), the following ones succeed
    const CadPartResult failed = queued[0].get();
    EXPECT_EQ(failed.error.code, "ogen.rejected");
    for (std::size_t i = 1; i < queued.size(); ++i) EXPECT_TRUE(queued[i].get().ok()) << i;
    const OgenStatus after = svc.status();
    EXPECT_EQ(after.state, OgenStatus::State::available);                     // the last call succeeded: healthy again
    EXPECT_EQ(after.calls_ok, 1u + OgenService::kMaxQueue - 1u);
    EXPECT_EQ(after.calls_failed, 1u);
    EXPECT_EQ(after.engine_version, "1.1.0");
    EXPECT_NE(svc.status_json().find("\"calls_failed\":1"), std::string::npos);
}

TEST(OgenService, FailuresAreVisibleInStatusAndAbsenceIsNotAnError) {
    Harness h;
    h.responder = [](FakeChannel& c, const FakeChannel::Request&) { c.crash(); };
    OgenService svc(std::make_shared<OgenAdapter>(h.config(), h.factory()));
    const CadPartResult r = svc.submit(request()).get();
    EXPECT_EQ(r.error.code, "ogen.crashed");
    EXPECT_EQ(svc.status().state, OgenStatus::State::failed);
    EXPECT_NE(svc.status().detail.find("ogen.crashed"), std::string::npos);
    EXPECT_NE(svc.status_json().find("\"state\":\"failed\""), std::string::npos);
    // not configured / missing executable: reported, requests are answered immediately, nothing is spawned
    TempDir dir;
    OgenConfig none;
    none.work_dir = dir.path;
    OgenService absent(std::make_shared<OgenAdapter>(none));
    EXPECT_EQ(absent.status().state, OgenStatus::State::not_configured);
    EXPECT_NE(absent.status_json().find("not-configured"), std::string::npos);
    auto f = absent.submit(request());
    ASSERT_EQ(f.wait_for(0ms), std::future_status::ready);
    EXPECT_EQ(f.get().error.code, "ogen.not_configured");
    none.executable = dir.path / "Ogen.exe";
    OgenService missing(std::make_shared<OgenAdapter>(none));
    EXPECT_EQ(missing.status().state, OgenStatus::State::unavailable);
    EXPECT_EQ(missing.submit(request()).get().error.code, "ogen.unavailable");
}

TEST(OgenService, ShutdownCancelsTheRunningCallAndSatisfiesEveryFuture) {
    Harness h;
    std::promise<void> started;
    std::once_flag once;
    h.responder = good([&](FakeChannel&, const FakeChannel::Request& r, std::string out) -> std::optional<std::string> {
        if (r.method == "cad.create") { std::call_once(once, [&] { started.set_value(); }); return std::nullopt; }
        return out;
    });
    OgenConfig cfg = h.config();
    cfg.call_timeout = 60s;
    cfg.total_timeout = 120s;
    std::future<CadPartResult> running, waiting;
    {
        OgenService svc(std::make_shared<OgenAdapter>(cfg, h.factory()));
        running = svc.submit(request("run"));
        ASSERT_EQ(started.get_future().wait_for(10s), std::future_status::ready);
        waiting = svc.submit(request("wait"));
    }                                                                         // destroyed with a call in flight and one queued
    ASSERT_EQ(running.wait_for(10s), std::future_status::ready);
    ASSERT_EQ(waiting.wait_for(10s), std::future_status::ready);
    EXPECT_EQ(running.get().error.code, "ogen.cancelled");
    EXPECT_EQ(waiting.get().error.code, "ogen.cancelled");
}

// --- the real process channel, against a fake Ogen.exe ------------------------------------------------------------------------------
#if defined(_WIN32) && defined(CEA_FAKE_OGEN)
namespace {

struct ProcHarness {
    TempDir dir;
    fs::path exe = dir.path / "Ogen.exe";
    fs::path pidfile = dir.path / "pid.txt";
    ProcHarness(const char* mode) {
        fs::copy_file(CEA_FAKE_OGEN, exe);
        SetEnvironmentVariableA("CEA_FAKE_OGEN_MODE", mode);
        SetEnvironmentVariableA("CEA_FAKE_OGEN_PIDFILE", pidfile.string().c_str());
    }
    ~ProcHarness() {
        SetEnvironmentVariableA("CEA_FAKE_OGEN_MODE", nullptr);
        SetEnvironmentVariableA("CEA_FAKE_OGEN_PIDFILE", nullptr);
    }
    OgenConfig config(std::chrono::milliseconds timeout = 3000ms) const {
        OgenConfig c;
        c.executable = exe;
        c.work_dir = dir.path / "work";
        c.startup_timeout = c.call_timeout = timeout;
        c.total_timeout = 20s;
        c.max_line_bytes = 1u << 20;
        return c;
    }
    /// True when the process recorded in the pid file no longer exists (or has exited).
    bool child_gone() const {
        std::ifstream f(pidfile);
        unsigned long pid = 0;
        f >> pid;
        if (pid == 0) return false;
        HANDLE h = OpenProcess(SYNCHRONIZE, FALSE, static_cast<DWORD>(pid));
        if (h == nullptr) return true;
        const bool exited = WaitForSingleObject(h, 5000) == WAIT_OBJECT_0;
        CloseHandle(h);
        return exited;
    }
};

}  // namespace

TEST(OgenProcess, ARealChildProcessRunsTheWholeSequenceAndIsGoneAfterwards) {
    ProcHarness p("good");
    OgenAdapter a(p.config());
    CadPartRequest req = request("proc");
    req.parameters = {{"w", "5"}};
    const CadPartResult r = a.build_part(req);
    ASSERT_TRUE(r.ok()) << r.error.code << ": " << r.error.message;
    EXPECT_EQ(r.report.kernel, "Fake Kernel");
    EXPECT_EQ(r.stl.size(), 84u + 50u * 12u);
    EXPECT_TRUE(p.child_gone());
    EXPECT_FALSE(fs::exists(p.dir.path / "work" / "call-0"));
}

TEST(OgenProcess, ASilentChildIsTimedOutAndKilled) {
    ProcHarness p("silent");
    OgenAdapter a(p.config(300ms));
    const CadPartResult r = a.build_part(request());
    EXPECT_EQ(r.error.code, "ogen.timeout");
    EXPECT_TRUE(p.child_gone());
}

TEST(OgenProcess, AChildThatHangsMidwayIsKilled) {
    ProcHarness p("hang_after_create");
    OgenAdapter a(p.config(500ms));
    EXPECT_EQ(a.build_part(request()).error.code, "ogen.timeout");
    EXPECT_TRUE(p.child_gone());
}

TEST(OgenProcess, ACrashingChildIsReported) {
    ProcHarness p("crash");
    OgenAdapter a(p.config());
    EXPECT_EQ(a.build_part(request()).error.code, "ogen.crashed");
    EXPECT_TRUE(p.child_gone());
}

TEST(OgenProcess, GarbageAndWrongIdsAreProtocolErrors) {
    {
        ProcHarness p("garbage");
        OgenAdapter a(p.config());
        EXPECT_EQ(a.build_part(request()).error.code, "ogen.protocol");
        EXPECT_TRUE(p.child_gone());
    }
    ProcHarness p("badid");
    OgenAdapter a(p.config());
    EXPECT_EQ(a.build_part(request()).error.code, "ogen.protocol");
    EXPECT_TRUE(p.child_gone());
}

TEST(OgenProcess, AFloodingChildCannotExhaustMemoryOrBlockTheCaller) {
    ProcHarness p("flood");
    OgenConfig cfg = p.config();
    cfg.max_line_bytes = 64 * 1024;
    OgenAdapter a(cfg);
    const CadPartResult r = a.build_part(request());
    EXPECT_EQ(r.error.code, "ogen.oversize");
    EXPECT_TRUE(p.child_gone());
}

TEST(OgenProcess, CancelEndsARealHungChild) {
    ProcHarness p("silent");
    OgenConfig cfg = p.config(60s);
    cfg.total_timeout = 120s;
    OgenAdapter a(cfg);
    auto fut = std::async(std::launch::async, [&] { return a.build_part(request()); });
    for (int i = 0; i < 200 && !fs::exists(p.pidfile); ++i) std::this_thread::sleep_for(20ms);   // wait for the child to start (bounded)
    a.cancel();
    ASSERT_EQ(fut.wait_for(15s), std::future_status::ready);
    EXPECT_EQ(fut.get().error.code, "ogen.cancelled");
    EXPECT_TRUE(p.child_gone());
}
#endif

// --- the real, released OGEN 1.1.0 (only when CEA_OGEN_EXE points at it) -------------------------------------------------------------
namespace {
std::string read_text(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
}  // namespace

TEST(OgenReal, ReleasedOgenBuildsExportsAndRoundTripsIntoTheRobotics) {
    const char* exe = std::getenv("CEA_OGEN_EXE");
    if (exe == nullptr || *exe == '\0') GTEST_SKIP() << "CEA_OGEN_EXE is not set: real OGEN 1.1.0 integration not run (the fake-peer and fake-process tests above still ran)";
    TempDir dir;
    OgenConfig cfg;
    cfg.executable = exe;
    cfg.work_dir = dir.path / "work";
    OgenAdapter a(cfg);
    std::string why;
    ASSERT_TRUE(a.available(&why)) << why;

    CadPartRequest req;
    req.name = "obstacles";
    req.document_json = read_text(std::string(CEA_GEOMETRY_FIXTURES) + "/ogen_obstacles_m.json");
    const CadPartResult r = a.build_part(req);
    ASSERT_TRUE(r.ok()) << r.error.code << ": " << r.error.message;
    EXPECT_EQ(r.engine_version.substr(0, 4), "1.1.");
    EXPECT_TRUE(r.report.valid);
    EXPECT_NEAR(r.report.volume, 7.256637061, 1e-6);                       // 4 x 0.5 x 3 box + r 0.4, h 2.5 cylinder
    EXPECT_EQ(r.report.solids, 2);
    EXPECT_EQ(r.report.unit, "m");
    EXPECT_NE(r.report.kernel.find("Open CASCADE"), std::string::npos);
    EXPECT_NE(r.document_json.find("\"ogen-cad\""), std::string::npos);

    // the exported STL (millimetres, as verified) goes through the same import path as any other geometry
    GeometryLibrary lib(dir.path / "geometry");
    std::string hash;
    const MeshError imp = lib.import_stl("farm-a", "obstacles", r.stl, Unit::millimetre, SourceFrame::z_up, "ogen-cad-document", "pai:obstacles", r.engine_version, "", false, &hash);
    ASSERT_TRUE(imp.ok()) << imp.code << ": " << imp.message;
    const LoadResult loaded = lib.load("farm-a", "obstacles");
    ASSERT_TRUE(loaded.ok()) << loaded.error.message;
    const Aabb& b = loaded.geometry->mesh->bounds();
    EXPECT_NEAR(b.lo.x, -3.4, 1e-4);
    EXPECT_NEAR(b.hi.x, 6.0, 1e-4);
    EXPECT_NEAR(b.hi.z, 3.0, 1e-4);
    RayHit hit;
    ASSERT_TRUE(loaded.geometry->mesh->raycast({0, -2.75, 1.5}, {1, 0, 0}, 50, hit));
    EXPECT_NEAR(hit.t, 2.0, 1e-4);                                          // the wall's west face, in metres, in ENU
    // OGEN's STL export is deterministic: this build reproduces the checked-in fixture byte for byte, so the content hash matches
    const auto fixture = read_all(std::string(CEA_GEOMETRY_FIXTURES) + "/ogen_1_1_0_obstacles_mm.stl");
    EXPECT_EQ(r.stl, fixture);
    StlOptions o;
    o.unit = Unit::millimetre;
    EXPECT_EQ(read_stl(fixture, o).mesh->content_hash(), hash);

    // a parameter change takes effect, in a document whose unit is millimetres (the STL is still millimetres)
    CadPartRequest mm;
    mm.name = "wall";
    mm.document_json = read_text(std::string(CEA_GEOMETRY_FIXTURES) + "/ogen_wall_mm.json");
    mm.parameters = {{"w", "5000"}};
    const CadPartResult w = a.build_part(mm);
    ASSERT_TRUE(w.ok()) << w.error.code << ": " << w.error.message;
    EXPECT_NEAR(w.report.volume, 5000.0 * 500.0 * 3000.0, 1.0);
    EXPECT_NEAR(w.report.bounds_max.x, 7000.0, 1e-6);                       // report is in the document unit (mm)
    const MeshResult wm = read_stl(w.stl, o);
    ASSERT_TRUE(wm.ok());
    EXPECT_NEAR(wm.mesh->bounds().hi.x, 7.0, 1e-4);                         // STL is millimetres whatever the document unit: 7000 mm = 7 m
    EXPECT_NE(w.document_json.find("\"5000\""), std::string::npos);

    // refusals come back as typed errors, and OGEN stays usable afterwards
    CadPartRequest bad;
    bad.name = "bad";
    bad.document_json = R"({"format":"ogen-cad","version":9})";
    const CadPartResult br = a.build_part(bad);
    EXPECT_EQ(br.error.code, "ogen.rejected");
    EXPECT_NE(br.error.message.find("not supported"), std::string::npos);
    CadPartRequest empty;
    empty.name = "empty";
    empty.document_json = R"({"format":"ogen-cad","version":1,"unit":"mm","parameters":[],"features":[]})";
    EXPECT_EQ(a.build_part(empty).error.code, "ogen.rejected");              // nothing to export
    CadPartRequest param = req;
    param.parameters = {{"no_such_parameter", "1"}};
    (void)a.build_part(param);                                              // OGEN adds unknown parameters; the call must simply return (no crash, no hang)
    // a deadline far too short for a real start: the process is killed and the error is typed
    OgenConfig hurried = cfg;
    hurried.startup_timeout = 1ms;
    hurried.total_timeout = 1ms;
    EXPECT_EQ(OgenAdapter(hurried).build_part(req).error.code, "ogen.timeout");
    EXPECT_TRUE(a.build_part(req).ok());                                    // and a normal call right after still works
    // the service reports the executable as present and not running
    OgenService svc(std::make_shared<OgenAdapter>(cfg));
    EXPECT_EQ(svc.status().state, OgenStatus::State::available);
    const CadPartResult viaSvc = svc.submit(req).get();
    ASSERT_TRUE(viaSvc.ok()) << viaSvc.error.message;
    EXPECT_EQ(svc.status().engine_version.substr(0, 4), "1.1.");
}

}  // namespace blackbox::geometry
