// cea-virtual-bench: measures the virtual-device stack on the machine it runs on.
//   SENSOR  single-thread sensor-model throughput (LiDAR points/s, GPS/IMU samples/s), no bus, no policy
//   FLEET   N virtual devices pumped through the real DeviceManager + TopicBus + PolicyEngine + audit ledger with one
//           draining subscriber per topic and one deliberately slow subscriber: pump latency, message/byte rates, CPU, memory,
//           queue utilisation, drops. Simulated time advances 100 ms per pump with no sleeping, so "real-time factor" is
//           (simulated seconds) / (wall seconds) on ONE pump thread.
//   RECORD  the same fleet with the existing .cear recorder attached to a real directory: recorder drops, queue depth,
//           offer() cost on the pump thread, bytes written.
// Usage: cea-virtual-bench [--pumps N] [--dir PATH]
// The numbers describe THIS build (see the CMAKE_BUILD_TYPE line printed first). Debug/sanitizer builds are for relative
// comparison only and must not be quoted as performance.

#include "blackbox/hitl/ed25519.hpp"
#include "blackbox/ledger/ledger.hpp"
#include "blackbox/policy/policy.hpp"
#include "blackbox/recording/service.hpp"
#include "blackbox/robotics/bus.hpp"
#include "blackbox/robotics/manager.hpp"
#include "blackbox/robotics/sim.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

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
double rss_mb() {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof pmc)) return static_cast<double>(pmc.PeakWorkingSetSize) / (1 << 20);
#endif
    return 0;
}
double cpu_seconds() {
#if defined(_WIN32)
    FILETIME c, e, k, u;
    if (GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u)) {
        const auto v = [](FILETIME f) { return static_cast<double>((static_cast<std::uint64_t>(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; };
        return v(k) + v(u);
    }
#endif
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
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
};

/// Ray-cast pre-filter A/B: the same rays through raycast() and raycast_reference() (every shape tested exactly), alternating in blocks so
/// machine load affects both equally. The two must agree on every ray (the unit test proves bit identity); this reports the speed ratio.
void raycast_ab() {
    const robotics::Environment street = robotics::Environment::street();
    constexpr int kBlock = 20000, kRounds = 10;
    std::vector<robotics::Vec3> dirs;
    for (int i = 0; i < kBlock; ++i) {
        const double az = (i % 480) * 0.75 * 3.14159265358979 / 180.0 - 3.14159265, pitch = (-15.0 + (i / 480 % 32) * 1.0) * 3.14159265358979 / 180.0;
        dirs.push_back({std::cos(pitch) * std::cos(az), std::cos(pitch) * std::sin(az), std::sin(pitch)});
    }
    double fast_s = 0, ref_s = 0;
    std::size_t hits_fast = 0, hits_ref = 0;
    for (int r = 0; r < kRounds; ++r) {
        auto t0 = Clock::now();
        for (const auto& d : dirs) hits_fast += street.raycast({0, 0, 1.8}, d, 80.0, 0.1 * r).has_value();
        fast_s += secs(Clock::now() - t0);
        t0 = Clock::now();
        for (const auto& d : dirs) hits_ref += street.raycast_reference({0, 0, 1.8}, d, 80.0, 0.1 * r).has_value();
        ref_s += secs(Clock::now() - t0);
    }
    const double n = static_cast<double>(kBlock) * kRounds;
    std::printf("RAYCAST street, %zu shapes: pre-filter %6.0f ns/ray | every shape %6.0f ns/ray | speed-up %.2fx | hits agree: %s\n", street.shapes().size(), 1e9 * fast_s / n, 1e9 * ref_s / n,
                ref_s / fast_s, hits_fast == hits_ref ? "yes" : "NO");
}

void sensors() {
    raycast_ab();
    const robotics::Environment street = robotics::Environment::street();
    robotics::VehicleState v;
    robotics::SampleContext c;
    c.env = &street;
    c.vehicle = &v;
    c.now_ns = 1'800'000'000'000'000'000;
    const auto lidar_case = [&](const char* label, std::map<std::string, std::string> cfg, int n) {
        robotics::LidarModel l;
        (void)l.configure(cfg);
        std::size_t points = 0;
        const auto t0 = Clock::now();
        for (int i = 0; i < n; ++i) {
            c.now_ns += 100'000'000;
            c.sim_t += 0.1;
            points += static_cast<std::size_t>(std::get<std::int64_t>(l.sample(c, robotics::SampleMode::normal).fields.at("point_count")));
        }
        const double s = secs(Clock::now() - t0);
        std::printf("SENSOR lidar %-28s %6zu rays: %7.2f ms/scan  %7.1f scans/s  %6.2f Mpoints/s\n", label, l.ray_count(), 1000 * s / n, n / s, static_cast<double>(points) / s / 1e6);
    };
    lidar_case("default 32x480", {}, 30);
    lidar_case("16 rings x 0.75deg", {{"rings", "16"}}, 60);
    lidar_case("64 rings x 0.4deg", {{"rings", "64"}, {"h_res_deg", "0.4"}}, 10);
    lidar_case("32x480 on open_field", {}, 30);
    const auto scalar_case = [&](const char* label, robotics::SensorModel& m, int n) {
        const auto t0 = Clock::now();
        for (int i = 0; i < n; ++i) {
            c.now_ns += 1000;
            (void)m.sample(c, robotics::SampleMode::normal);
        }
        std::printf("SENSOR %-34s %9.0f samples/s\n", label, n / secs(Clock::now() - t0));
    };
    robotics::GpsModel gps;
    robotics::ImuModel imu;
    scalar_case("gps", gps, 200000);
    scalar_case("imu", imu, 200000);
}

struct FleetResult {
    double wall_s{0}, cpu_s{0}, p50_ms{0}, p99_ms{0}, max_ms{0};
    std::size_t messages{0}, bytes{0}, devices{0}, topics{0};
    double max_queue_fill{0};
    std::uint64_t slow_dropped{0};
};

FleetResult run_fleet(const char* label, int rovers, int drones, int sensors_n, int pumps, bool record, const std::filesystem::path& dir) {
    Stack s;
    int n = 0;
    for (int i = 0; i < rovers; ++i) s.add(robotics::DeviceType::rover, "rover-" + std::to_string(n++), {{"environment", "street"}});
    for (int i = 0; i < drones; ++i) s.add(robotics::DeviceType::quadcopter, "drone-" + std::to_string(n++));
    for (int i = 0; i < sensors_n; ++i) s.add(robotics::DeviceType::generic_sensor, "sensor-" + std::to_string(n++));
    std::vector<std::shared_ptr<robotics::Subscription>> drained, slow;
    for (const auto& t : s.bus->topics(s.op)) {
        drained.push_back(std::get<std::shared_ptr<robotics::Subscription>>(s.bus->subscribe(s.op, t.name, {256, robotics::OverflowPolicy::drop_oldest})));
        slow.push_back(std::get<std::shared_ptr<robotics::Subscription>>(s.bus->subscribe(s.op, t.name, {32, robotics::OverflowPolicy::drop_oldest})));
    }
    std::unique_ptr<storage::lsm::DirectoryFileSystem> disk;
    std::unique_ptr<recording::RecordingService> rec;
    if (record) {
        std::filesystem::remove_all(dir);
        disk = std::make_unique<storage::lsm::DirectoryFileSystem>(dir);
        rec = std::make_unique<recording::RecordingService>(*disk, *s.access, *s.bus);
        (void)rec->start(s.op, "bench");
    }
    FleetResult r;
    r.devices = static_cast<std::size_t>(n);
    r.topics = drained.size();
    std::vector<double> pump_ms;
    const double cpu0 = cpu_seconds();
    const auto t0 = Clock::now();
    for (int i = 0; i < pumps; ++i) {
        s.now_ms += 100;
        const auto a = Clock::now();
        const auto st = s.manager->pump(s.op, s.now_ms * 1'000'000);
        pump_ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - a).count());
        r.messages += st.published;
        for (std::size_t k = 0; k < drained.size(); ++k) {
            r.max_queue_fill = std::max(r.max_queue_fill, static_cast<double>(drained[k]->pending()) / 256.0);
            for (const auto& m : drained[k]->poll()) r.bytes += m.blob ? m.blob->size() : 64;
        }
    }
    r.wall_s = secs(Clock::now() - t0);
    r.cpu_s = cpu_seconds() - cpu0;
    for (auto& q : slow) r.slow_dropped += q->dropped();
    r.p50_ms = percentile(pump_ms, 0.5);
    r.p99_ms = percentile(pump_ms, 0.99);
    r.max_ms = percentile(pump_ms, 1.0);
    const double sim_s = pumps * 0.1;
    std::printf("FLEET %-22s %3zu dev %3zu topics | pump p50 %7.2f ms p99 %7.2f ms max %7.2f ms | RTF %6.1fx | %7.0f msg/s %7.1f MB/s | CPU %5.1f%% of one core | queue max %3.0f%% | slow-sub drops %llu\n",
                label, r.devices, r.topics, r.p50_ms, r.p99_ms, r.max_ms, sim_s / r.wall_s, static_cast<double>(r.messages) / r.wall_s, static_cast<double>(r.bytes) / r.wall_s / 1e6,
                100.0 * r.cpu_s / r.wall_s, 100.0 * r.max_queue_fill, static_cast<unsigned long long>(r.slow_dropped));
    if (rec) {
        (void)rec->status();
        const auto st = rec->status();  // queue depth / write latency as the recorder saw them while the fleet was running
        auto stopped = rec->stop(s.op);
        if (std::holds_alternative<recording::SessionInfo>(stopped)) {
            const auto& info = std::get<recording::SessionInfo>(stopped);
            std::printf("RECORD %-21s wrote %llu msgs, %.1f MB, dropped %llu, max recorder queue depth %llu, max disk write %.2f ms\n", label,
                        static_cast<unsigned long long>(info.message_count), static_cast<double>(info.file_bytes) / (1 << 20), static_cast<unsigned long long>(info.dropped),
                        static_cast<unsigned long long>(st.max_queue_depth), static_cast<double>(st.max_write_latency_us) / 1000.0);
        }
    }
    return r;
}

}  // namespace

int main(int argc, char** argv) {
    int pumps = 100;
    std::filesystem::path dir = std::filesystem::temp_directory_path() / "cea-virtual-bench";
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        if (a == "--pumps") pumps = std::atoi(argv[i + 1]);
        else if (a == "--dir") dir = argv[i + 1];
    }
#ifdef NDEBUG
    std::printf("BUILD: NDEBUG defined (optimised, no assertions)\n");
#else
    std::printf("BUILD: NDEBUG not defined (Debug and/or sanitizers): relative numbers only, not performance\n");
#endif
    sensors();
    std::printf("-- one pump thread, 100 ms of simulated time per pump, no sleeping; policy engine + audit ledger on every publish --\n");
    run_fleet("1 rover", 1, 0, 0, pumps, false, dir);
    run_fleet("1 rover + 1 drone", 1, 1, 0, pumps, false, dir);
    run_fleet("4 rovers", 4, 0, 0, pumps, false, dir);
    run_fleet("8 rovers", 8, 0, 0, pumps, false, dir);
    run_fleet("16 drones", 0, 16, 0, pumps, false, dir);
    run_fleet("64 drones", 0, 64, 0, pumps, false, dir);
    run_fleet("2r+8d+16 sensors", 2, 8, 16, pumps, false, dir);
    run_fleet("4 rovers + recording", 4, 0, 0, pumps, true, dir);
    run_fleet("2r+8d+16s + recording", 2, 8, 16, pumps, true, dir);
    std::printf("PEAK working set: %.0f MB\n", rss_mb());
    std::filesystem::remove_all(dir);
    return 0;
}
