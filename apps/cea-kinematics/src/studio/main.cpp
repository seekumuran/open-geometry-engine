// cea-studio-server: loopback WebSocket server for CEA-Kinematics-SWE Studio, backed by the
// CloudCaisson robotics stack with simulated devices. Prints one JSON line on stdout when ready:
//   {"event":"listening","port":N,"viewer_token":"...","operator_token":"..."}
// Tokens are bearer credentials: they are printed to stdout only, never logged elsewhere.

#include "blackbox/version.hpp"
#include "dev_stack.hpp"
#include "ws_transport.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <thread>

namespace {
std::atomic<bool> g_stop{false};
extern "C" void on_signal(int) { g_stop = true; }

std::int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}  // namespace

int main(int argc, char** argv) {
    // Say why we died: an uncaught exception on any thread otherwise prints only "terminating".
    std::set_terminate([] {
        try {
            if (const auto e = std::current_exception()) std::rethrow_exception(e);
            std::fputs("terminate: called without an active exception\n", stderr);
        } catch (const std::exception& ex) {
            std::fprintf(stderr, "terminate: uncaught exception: %s\n", ex.what());
        } catch (...) {
            std::fputs("terminate: uncaught non-standard exception\n", stderr);
        }
        std::abort();
    });
    cea::studio::WsOptions opt;
    opt.port = 8765;
    long ttl_s = 3600;
    std::string recordings_dir = "cea-recordings";
    std::string geometry_dir = "cea-geometry";
    std::string ogen_exe;
    if (const char* e = std::getenv("CEA_OGEN_EXE")) ogen_exe = e;
    std::vector<std::string> extra_origins;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--version") {
            std::puts((std::string("cea-studio-server ") + std::string(blackbox::kVersionString) + " (" + CEA_BUILD_CONFIG + ")").c_str());
            return 0;
        }
        if (a == "--help" || a == "-h") {
            std::puts(R"HELP(cea-studio-server: loopback WebSocket server for the CEA Studio, with software-simulated devices (no hardware).
usage: cea-studio-server [--port N] [--origin URL]... [--token-ttl-seconds N] [--recordings-dir PATH] [--geometry-dir PATH] [--ogen-exe PATH]
  --port N               TCP port on 127.0.0.1 (default 8765; 0 = any free port)
  --origin URL           additionally allow this web origin (default: http://localhost:5173 and http://127.0.0.1:5173)
  --token-ttl-seconds N  lifetime of the printed viewer/operator tokens (default 3600, max 86400)
  --recordings-dir PATH  where .cear recordings are stored (default ./cea-recordings)
  --geometry-dir PATH    imported geometry (default ./cea-geometry)
  --ogen-exe PATH        optional OGEN 1.1.0 executable (Windows only; or env CEA_OGEN_EXE)
There is no TLS: the server accepts loopback connections only and prints bearer tokens on stdout.)HELP");
            return 0;
        }
        if (a == "--port" && i + 1 < argc) opt.port = std::atoi(argv[++i]);
        else if (a == "--origin" && i + 1 < argc) extra_origins.emplace_back(argv[++i]);
        else if (a == "--recordings-dir" && i + 1 < argc) recordings_dir = argv[++i];
        else if (a == "--geometry-dir" && i + 1 < argc) geometry_dir = argv[++i];
        else if (a == "--ogen-exe" && i + 1 < argc) ogen_exe = argv[++i];
        else if (a == "--token-ttl-seconds" && i + 1 < argc) ttl_s = std::atol(argv[++i]);
        else {
            std::fprintf(stderr, "usage: cea-studio-server [--port N] [--origin URL]... [--token-ttl-seconds N] [--recordings-dir PATH] [--geometry-dir PATH] [--ogen-exe PATH]\n");
            return 2;
        }
    }
    if (opt.port < 0 || opt.port > 65535 || ttl_s <= 0 || ttl_s > 86400) {
        std::fprintf(stderr, "invalid --port or --token-ttl-seconds\n");
        return 2;
    }
    for (auto& o : extra_origins) opt.allowed_origins.push_back(std::move(o));

    try {
        auto disk = std::make_shared<blackbox::storage::lsm::DirectoryFileSystem>(recordings_dir);  // recordings persist here
        cea::studio::DevStack stack(blackbox::policy::system_now_ms, now_ns, disk, {}, std::filesystem::absolute(geometry_dir),
                                    ogen_exe.empty() ? std::filesystem::path{} : std::filesystem::absolute(ogen_exe));
        stack.attach_simulators();
        cea::studio::WsTransport transport(stack.gateway(), opt);
        if (const std::string err = transport.start(); !err.empty()) {
            std::fprintf(stderr, "cannot listen on 127.0.0.1:%d: %s\n", opt.port, err.c_str());
            return 1;
        }
        std::signal(SIGINT, on_signal);
        std::signal(SIGTERM, on_signal);
        std::printf("{\"event\":\"listening\",\"port\":%d,\"viewer_token\":\"%s\",\"operator_token\":\"%s\"}\n",
                    transport.port(), stack.issue_token("viewer", ttl_s).c_str(), stack.issue_token("operator", ttl_s).c_str());
        std::fflush(stdout);
        // Fixed-rate loop on a steady clock: devices gate their own emission rate, so the tick only
        // needs to be finer than the fastest device period.
        auto next = std::chrono::steady_clock::now();
        auto last = next;
        while (!g_stop) {
            (void)stack.pump_once(now_ns());
            const auto now = std::chrono::steady_clock::now();
            stack.gateway().tick(std::chrono::duration_cast<std::chrono::nanoseconds>(now - last).count());  // advances playback
            last = now;
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
        }
        transport.stop();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "fatal: %s\n", e.what());
        return 1;
    }
    return 0;
}
