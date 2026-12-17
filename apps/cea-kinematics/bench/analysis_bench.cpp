// cea-analysis-bench: measures the Intelligence engine on the machine it runs on.
//   ENGINE     per-message cost of Analyzer::feed by schema (real simulator output: LiDAR clouds, GPS, IMU, scalar, status)
//   RECORDING  analyze_recording over a recording of the real fleet written by the existing .cear recorder to a real directory:
//              wall time, messages/s, MB/s read, report size, peak working-set growth, and determinism (two runs, identical JSON)
//   IMPACT     the fleet pumped through the real DeviceManager + TopicBus with the .cear recorder attached, with and without
//              analysis running beside it on another thread (live snapshots in a tight loop = worst case; and a recording analysis):
//              pump latency, messages published, recorder drops
// Usage: cea-analysis-bench [--pumps N] [--dir PATH]
// The numbers describe THIS build (see the first line). Debug/sanitizer builds are for relative comparison only.

#include "blackbox/analysis/sources.hpp"
#include "blackbox/hitl/ed25519.hpp"
#include "blackbox/ledger/ledger.hpp"
#include "blackbox/policy/policy.hpp"
#include "blackbox/recording/service.hpp"
#include "blackbox/robotics/bus.hpp"
#include "blackbox/robotics/manager.hpp"
#include "blackbox/robotics/sim.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <string>
#include <thread>

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#endif

using namespace blackbox;
using Clock = std::chrono::steady_clock;

namespace {

double secs(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
}
double working_set_mb(bool peak) {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof pmc)) return static_cast<double>(peak ? pmc.PeakWorkingSetSize : pmc.WorkingSetSize) / (1 << 20);
#endif
    (void)peak;
    return 0;
}

constexpr const char* kPolicy = R"({
  "version": "bench",
  "roles": {"operator": {"grants": [{"actions": ["device.*", "topic.*", "recording.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]}}
})";
constexpr std::int64_t kT0Ms = 1'800'000'000'000;

struct Stack {
    std::shared_ptr<const policy::PolicySet> set;
    policy::AuditLog log{std::size_t{8192}};
    std::unique_ptr<policy::PolicyEngine> engine;
    std::unique_ptr<ledger::AuditLedger> ledger;
    std::unique_ptr<robotics::AccessControl> access;
    std::unique_ptr<robotics::DeviceRegistry> registry;
    std::unique_ptr<robotics::TopicBus> bus;
    std::unique_ptr<robotics::DeviceManager> manager;
    policy::Principal op;
    std::int64_t now_ms{kT0Ms};

    Stack() {
        auto parsed = policy::PolicySet::parse_json(kPolicy);
        set = std::get<std::shared_ptr<const policy::PolicySet>>(parsed);
        engine = std::make_unique<policy::PolicyEngine>(set, &log);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{1});
        (void)ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger);
        access = std::make_unique<robotics::AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<robotics::DeviceRegistry>(*access);
        bus = std::make_unique<robotics::TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<robotics::DeviceManager>(*access, *registry, *bus);
        op.subject = "svc:bench";
        op.tenant = "bench";
        op.roles = {"operator"};
        op.clearance = policy::Sensitivity::internal;
        op.not_before_ms = kT0Ms - 60'000;
        op.expires_ms = kT0Ms + 24LL * 3'600'000;
    }
    void add(robotics::DeviceType type, const std::string& id, std::map<std::string, std::string> cfg = {}) {
        robotics::VirtualDeviceSpec spec{id, "bench", type, std::move(cfg)};
        auto r = robotics::create_virtual_device(spec);
        if (!r.ok() || manager->attach(op, r.device)) {
            std::fprintf(stderr, "cannot create %s\n", id.c_str());
            std::exit(2);
        }
    }
    void fleet() {
        add(robotics::DeviceType::rover, "rover-1", {{"environment", "street"}});
        add(robotics::DeviceType::quadcopter, "drone-1");
        add(robotics::DeviceType::generic_sensor, "sensor-1");
    }
    robotics::PumpStats step() {
        now_ms += 100;
        return manager->pump(op, now_ms * 1'000'000);
    }
};

void engine_cost(int pumps) {
    Stack s;
    s.fleet();
    std::vector<std::shared_ptr<robotics::Subscription>> subs;
    for (const auto& t : s.bus->topics(s.op)) subs.push_back(std::get<std::shared_ptr<robotics::Subscription>>(s.bus->subscribe(s.op, t.name, {100000, robotics::OverflowPolicy::drop_oldest})));
    for (int i = 0; i < pumps; ++i) (void)s.step();
    std::vector<robotics::Message> msgs;
    for (auto& q : subs)
        for (auto& m : q->poll()) msgs.push_back(std::move(m));
    std::stable_sort(msgs.begin(), msgs.end(), [](const robotics::Message& a, const robotics::Message& b) { return a.receive_ns < b.receive_ns; });
    std::map<std::string, std::pair<double, std::size_t>> by_schema;  // seconds, count
    analysis::Analyzer a;
    for (const robotics::Message& m : msgs) {
        const auto t0 = Clock::now();
        a.feed(m);
        auto& e = by_schema[m.schema];
        e.first += secs(Clock::now() - t0);
        ++e.second;
    }
    const auto t0 = Clock::now();
    const analysis::Report r = a.report();
    const double rep_ms = 1000 * secs(Clock::now() - t0);
    const std::string json = analysis::to_json(r, "live", "bench");
    for (const auto& [schema, e] : by_schema)
        std::printf("ENGINE feed %-10s %6zu msgs  %9.2f us/msg  %10.0f msg/s\n", schema.c_str(), e.second, 1e6 * e.first / static_cast<double>(e.second), static_cast<double>(e.second) / e.first);
    std::printf("ENGINE report() over %zu messages, %zu channels: %.2f ms, JSON %.1f KB\n", msgs.size(), r.channels.size(), rep_ms, static_cast<double>(json.size()) / 1024);
}

std::string record_fleet(const std::filesystem::path& dir, int pumps, std::size_t& file_bytes) {
    std::filesystem::remove_all(dir);
    storage::lsm::DirectoryFileSystem disk(dir);
    Stack s;
    s.fleet();
    recording::RecordingService rec(disk, *s.access, *s.bus);
    auto id = rec.start(s.op, "analysis-bench");
    for (int i = 0; i < pumps; ++i) {
        (void)s.step();
        if (i % 20 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(5));  // let the writer thread keep up: this is a corpus, not a load test
    }
    auto info = rec.stop(s.op);
    file_bytes = std::holds_alternative<recording::SessionInfo>(info) ? std::get<recording::SessionInfo>(info).file_bytes : 0;
    return std::holds_alternative<std::string>(id) ? std::get<std::string>(id) : std::string{};
}

void recording_cost(const std::filesystem::path& dir, int pumps) {
    std::size_t bytes = 0;
    const std::string id = record_fleet(dir, pumps, bytes);
    storage::lsm::DirectoryFileSystem disk(dir);
    auto opened = recording::RecordingReader::open(disk, id);
    if (!std::holds_alternative<std::shared_ptr<recording::RecordingReader>>(opened)) {
        std::printf("RECORDING cannot open %s\n", id.c_str());
        return;
    }
    auto reader = std::get<std::shared_ptr<recording::RecordingReader>>(opened);
    const double ws0 = working_set_mb(false);
    const auto t0 = Clock::now();
    const analysis::Report r = analysis::analyze_recording(*reader);
    const double s1 = secs(Clock::now() - t0);
    const std::string j1 = analysis::to_json(r, "recording", id);
    const double ws1 = working_set_mb(true);
    const auto t1 = Clock::now();
    const std::string j2 = analysis::to_json(analysis::analyze_recording(*reader), "recording", id);
    const double s2 = secs(Clock::now() - t1);
    std::printf("RECORDING %d pumps (%.0f s simulated): %llu messages, %.1f MB file | analyze %.3f s (%.0f msg/s, %.1f MB/s read) | repeat %.3f s | JSON %.1f KB | working set %.0f -> peak %.0f MB | deterministic: %s | anomalies %zu\n",
                pumps, pumps * 0.1, static_cast<unsigned long long>(r.recording.messages_read), static_cast<double>(bytes) / (1 << 20), s1, static_cast<double>(r.recording.messages_read) / s1,
                static_cast<double>(bytes) / (1 << 20) / s1, s2, static_cast<double>(j1.size()) / 1024, ws0, ws1, j1 == j2 ? "yes" : "NO", r.anomalies.size());
}

struct ImpactResult {
    double p50{0}, p99{0}, max{0};
    std::size_t published{0};
    std::uint64_t dropped{0}, recorded{0};
};

enum class Beside { nothing, live_snapshots, recording_analysis };

ImpactResult impact(const char* label, Beside beside, int pumps, const std::filesystem::path& dir, const std::filesystem::path& corpus_dir, const std::string& corpus_id) {
    std::filesystem::remove_all(dir);
    storage::lsm::DirectoryFileSystem disk(dir);
    Stack s;
    s.fleet();
    recording::RecordingService rec(disk, *s.access, *s.bus);
    (void)rec.start(s.op, "impact");
    std::unique_ptr<analysis::LiveAnalysis> live;
    std::atomic<bool> stop{false};
    std::atomic<std::uint64_t> work{0};
    std::thread helper;
    storage::lsm::DirectoryFileSystem corpus(corpus_dir);
    if (beside == Beside::live_snapshots) {
        live = std::make_unique<analysis::LiveAnalysis>(*s.bus, s.op);
        live->pump();
        helper = std::thread([&] {
            while (!stop.load()) {
                (void)live->snapshot_json();
                ++work;
            }
        });
    } else if (beside == Beside::recording_analysis) {
        helper = std::thread([&] {
            while (!stop.load()) {
                auto o = recording::RecordingReader::open(corpus, corpus_id);
                if (auto* rd = std::get_if<std::shared_ptr<recording::RecordingReader>>(&o)) (void)analysis::to_json(analysis::analyze_recording(**rd), "recording", corpus_id);
                ++work;
            }
        });
    }
    ImpactResult r;
    std::vector<double> ms;
    for (int i = 0; i < pumps; ++i) {
        const auto a = Clock::now();
        r.published += s.step().published;
        ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - a).count());
    }
    stop = true;
    if (helper.joinable()) helper.join();
    auto info = rec.stop(s.op);
    if (std::holds_alternative<recording::SessionInfo>(info)) {
        r.dropped = std::get<recording::SessionInfo>(info).dropped;
        r.recorded = std::get<recording::SessionInfo>(info).message_count;
    }
    r.p50 = percentile(ms, 0.5);
    r.p99 = percentile(ms, 0.99);
    r.max = percentile(ms, 1.0);
    std::printf("IMPACT %-34s pump p50 %7.2f ms p99 %7.2f ms max %7.2f ms | published %zu | recorded %llu dropped %llu | analysis iterations beside it: %llu\n", label, r.p50, r.p99, r.max, r.published,
                static_cast<unsigned long long>(r.recorded), static_cast<unsigned long long>(r.dropped), static_cast<unsigned long long>(work.load()));
    return r;
}

}  // namespace

int main(int argc, char** argv) {
    int pumps = 600;
    std::filesystem::path dir = std::filesystem::temp_directory_path() / "cea-analysis-bench";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--pumps" && i + 1 < argc) pumps = std::atoi(argv[++i]);
        else if (a == "--dir" && i + 1 < argc) dir = argv[++i];
    }
#if defined(NDEBUG)
    std::printf("BUILD: NDEBUG defined (optimised, no assertions)\n");
#else
    std::printf("BUILD: NDEBUG not defined (Debug and/or sanitizers): relative numbers only, not performance\n");
#endif
    std::printf("hardware threads: %u\n\n", std::thread::hardware_concurrency());
    engine_cost(std::min(pumps, 300));
    std::printf("\n");
    recording_cost(dir / "corpus", pumps);
    std::printf("\n");
    std::size_t bytes = 0;
    const std::string id = record_fleet(dir / "corpus2", std::min(pumps, 300), bytes);
    const int n = std::min(pumps, 300);
    const ImpactResult base = impact("recording only (baseline)", Beside::nothing, n, dir / "i1", dir / "corpus2", id);
    const ImpactResult live = impact("+ live snapshots in a tight loop", Beside::live_snapshots, n, dir / "i2", dir / "corpus2", id);
    const ImpactResult ra = impact("+ recording analysis in a tight loop", Beside::recording_analysis, n, dir / "i3", dir / "corpus2", id);
    std::printf("\nIMPACT summary: pump p50 baseline %.2f ms, with live analysis %.2f ms (%+.1f%%), with recording analysis %.2f ms (%+.1f%%); recorder drops %llu / %llu / %llu\n", base.p50, live.p50,
                100.0 * (live.p50 - base.p50) / std::max(base.p50, 1e-9), ra.p50, 100.0 * (ra.p50 - base.p50) / std::max(base.p50, 1e-9), static_cast<unsigned long long>(base.dropped),
                static_cast<unsigned long long>(live.dropped), static_cast<unsigned long long>(ra.dropped));
    std::printf("PEAK working set: %.0f MB\n", working_set_mb(true));
    std::filesystem::remove_all(dir);
    return 0;
}
