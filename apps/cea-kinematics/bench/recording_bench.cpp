// cea-recording-bench: measures the CEAREC recorder, reader and player on real disk.
//   recording throughput and offer() latency (the pump-thread cost), disk write latency, queue depth, drops;
//   replay throughput; seek latency; index memory and process memory.
// Usage: cea-recording-bench [--dir PATH] [--scalars N] [--clouds N] [--points N]

#include "blackbox/recording/player.hpp"
#include "blackbox/recording/recorder.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <random>
#include <thread>

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#endif

using namespace blackbox;
using Clock = std::chrono::steady_clock;

namespace {

double secs(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
double percentile(std::vector<double>& v, double p) {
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

robotics::Message cloud(std::int64_t i, std::size_t points, std::mt19937& rng) {
    std::vector<float> xyzi(points * 4);
    for (float& f : xyzi) f = static_cast<float>(rng() % 10000) * 0.01f;
    robotics::Message m = robotics::make_point_cloud_xyzi("rover-1", "/rover-1/lidar", "rover_lidar", 1'800'000'000'000'000'000 + i * 100'000'000, xyzi);
    m.receive_ns = m.timestamp_ns;
    m.sequence = static_cast<std::uint64_t>(i);
    m.metadata["source"] = "simulated";
    return m;
}
robotics::Message gps(std::int64_t i) {
    robotics::Message m = robotics::make_gps("drone-1", "/drone-1/gps", "wgs84", 1'800'000'000'000'000'000 + i * 100'000'000, {12.97, 77.59, 30, 3, 14, 0.8});
    m.receive_ns = m.timestamp_ns;
    m.sequence = static_cast<std::uint64_t>(i);
    m.metadata["source"] = "simulated";
    return m;
}

}  // namespace

int main(int argc, char** argv) {
    std::filesystem::path dir = std::filesystem::temp_directory_path() / "cea-recording-bench";
    std::size_t scalars = 20000, clouds = 300, points = 14000;
    for (int i = 1; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        if (a == "--dir") dir = argv[i + 1];
        else if (a == "--scalars") scalars = static_cast<std::size_t>(std::atoll(argv[i + 1]));
        else if (a == "--clouds") clouds = static_cast<std::size_t>(std::atoll(argv[i + 1]));
        else if (a == "--points") points = static_cast<std::size_t>(std::atoll(argv[i + 1]));
    }
    std::filesystem::remove_all(dir);
    storage::lsm::DirectoryFileSystem disk(dir);
    std::mt19937 rng(1);
    const std::size_t cloud_bytes = points * 16;

    // ---- 1. recording: unthrottled producer (worst case for the queue) ---------------------------------------------------------
    {
        recording::RecorderOptions opt;  // defaults: 4096 messages / 64 MiB queue
        recording::Recorder rec(disk, opt, [] { return std::int64_t{1'800'000'000'000}; });
        (void)rec.start("bench-a", "bench", "bench");
        std::vector<double> offer_us;
        offer_us.reserve(scalars + clouds);
        std::size_t refused = 0;
        const auto t0 = Clock::now();
        for (std::size_t i = 0; i < std::max(scalars, clouds); ++i) {
            if (i < scalars) {
                const auto m = gps(static_cast<std::int64_t>(i));
                const auto a = Clock::now();
                refused += rec.offer({m.topic, m.schema, m.device_id, "bench"}, m) ? 0 : 1;
                offer_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - a).count());
            }
            if (i < clouds) {
                const auto m = cloud(static_cast<std::int64_t>(i), points, rng);
                const auto a = Clock::now();
                refused += rec.offer({m.topic, m.schema, m.device_id, "bench"}, m) ? 0 : 1;
                offer_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - a).count());
            }
        }
        const double offered_s = secs(Clock::now() - t0);
        (void)rec.wait_flushed(std::chrono::seconds(120));
        const auto st = rec.status();
        auto done = rec.stop();
        const double total_s = secs(Clock::now() - t0);
        const auto info = std::holds_alternative<recording::SessionInfo>(done) ? std::get<recording::SessionInfo>(done) : recording::SessionInfo{};
        std::printf("RECORD unthrottled: offered %zu scalar + %zu clouds (%zu B each) in %.2f s; wrote %llu msgs, dropped %llu (refused offers %zu)\n", scalars, clouds, cloud_bytes, offered_s,
                    static_cast<unsigned long long>(info.message_count), static_cast<unsigned long long>(info.dropped), refused);
        std::printf("RECORD throughput: %.0f msg/s, %.1f MB/s (file %.1f MB, %.2f s incl. drain/finalize)\n", static_cast<double>(info.message_count) / total_s,
                    static_cast<double>(info.file_bytes) / (1 << 20) / total_s, static_cast<double>(info.file_bytes) / (1 << 20), total_s);
        std::printf("RECORD offer() latency (pump-thread cost): p50 %.1f us  p99 %.1f us  max %.1f us\n", percentile(offer_us, 0.5), percentile(offer_us, 0.99), percentile(offer_us, 1.0));
        std::printf("RECORD disk: max write_at latency %.2f ms (last %.2f ms); max queue depth %llu of %zu\n", static_cast<double>(st.max_write_latency_us) / 1000.0,
                    static_cast<double>(st.last_write_latency_us) / 1000.0, static_cast<unsigned long long>(st.max_queue_depth), opt.max_queue_messages);
    }
    // ---- 2. recording: paced like the simulators (10 Hz gps + 10 Hz lidar): must lose nothing -----------------------------------------
    {
        recording::Recorder rec(disk, {}, [] { return std::int64_t{1'800'000'000'000}; });
        (void)rec.start("bench-b", "paced", "bench");
        const std::size_t n = 100;
        const auto t0 = Clock::now();
        for (std::size_t i = 0; i < n; ++i) {
            const auto g = gps(static_cast<std::int64_t>(i));
            const auto c = cloud(static_cast<std::int64_t>(i), points, rng);
            (void)rec.offer({g.topic, g.schema, g.device_id, "bench"}, g);
            (void)rec.offer({c.topic, c.schema, c.device_id, "bench"}, c);
            std::this_thread::sleep_until(t0 + std::chrono::milliseconds(100 * static_cast<long long>(i + 1)));
        }
        auto done = rec.stop();
        const auto info = std::get<recording::SessionInfo>(done);
        std::printf("RECORD paced 10 Hz x2 topics for %.1f s: wrote %llu, dropped %llu\n", secs(Clock::now() - t0), static_cast<unsigned long long>(info.message_count),
                    static_cast<unsigned long long>(info.dropped));
    }
    // ---- 3. open, replay, seek ----------------------------------------------------------------------------------------------------------
    {
        const double before = rss_mb();
        const auto t0 = Clock::now();
        auto r = recording::RecordingReader::open(disk, "bench-a");
        auto reader = std::get<std::shared_ptr<recording::RecordingReader>>(r);
        std::printf("OPEN finalized session (%llu msgs) in %.2f ms; index %.1f MB in memory\n", static_cast<unsigned long long>(reader->info().message_count),
                    secs(Clock::now() - t0) * 1000, static_cast<double>(reader->message_count() * sizeof(recording::Locator)) / (1 << 20));
        recording::Player p(reader);
        std::size_t emitted = 0;
        std::uint64_t bytes = 0;
        const recording::Player::Sink sink = [&](robotics::Message&& m, bool) {
            ++emitted;
            bytes += m.blob ? m.blob->size() : 0;
            return true;
        };
        p.stop(sink);
        p.set_speed(16.0);
        p.play(sink);
        const auto a = Clock::now();
        for (int k = 0; k < 100000 && p.status().state == recording::PlayState::playing; ++k) p.tick(1'000'000'000, sink);
        const double s = secs(Clock::now() - a);
        std::printf("REPLAY throughput: %zu msgs in %.2f s = %.0f msg/s, %.1f MB/s of payload\n", emitted, s, static_cast<double>(emitted) / s, static_cast<double>(bytes) / (1 << 20) / s);
        std::vector<double> seek_ms;
        std::mt19937_64 g(7);
        for (int k = 0; k < 200; ++k) {
            const auto t = reader->info().start_ns + static_cast<std::int64_t>(g() % static_cast<std::uint64_t>(reader->info().end_ns - reader->info().start_ns + 1));
            const auto b = Clock::now();
            p.seek(t, sink);
            seek_ms.push_back(secs(Clock::now() - b) * 1000);
        }
        std::printf("SEEK (index lookup + snapshot of every topic): p50 %.2f ms  p95 %.2f ms  max %.2f ms over 200 random seeks\n", percentile(seek_ms, 0.5), percentile(seek_ms, 0.95),
                    percentile(seek_ms, 1.0));
        std::printf("MEMORY peak working set %.0f MB (was %.0f MB before opening)\n", rss_mb(), before);
    }
    std::filesystem::remove_all(dir);
    return 0;
}
