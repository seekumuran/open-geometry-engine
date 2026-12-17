// A stand-in for Ogen.exe used by the adapter tests: speaks just enough of the PAI protocol (JSON-RPC 2.0, one message per line over
// stdin/stdout) to exercise the REAL process channel (pipes, job object, deadlines, kill) without OGEN or a GPU.
// Behaviour is chosen with the environment variable CEA_FAKE_OGEN_MODE; CEA_FAKE_OGEN_PIDFILE receives the process id.
//   good | silent | crash | garbage | flood | hang_after_create | badid

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#define FAKE_PID() static_cast<long>(GetCurrentProcessId())
#else
#include <unistd.h>
#define FAKE_PID() static_cast<long>(getpid())
#endif

namespace {

std::string field(const std::string& s, const std::string& key) {   // "key":"value" or "key":123
    const std::string k = "\"" + key + "\":";
    const auto p = s.find(k);
    if (p == std::string::npos) return {};
    auto i = p + k.size();
    if (s[i] == '"') {
        const auto e = s.find('"', i + 1);
        return s.substr(i + 1, e - i - 1);
    }
    auto e = i;
    while (e < s.size() && s[e] != ',' && s[e] != '}') ++e;
    return s.substr(i, e - i);
}

std::string report(const std::string& id, bool with_doc) {
    std::string r = "{\"area\":38.28849496,\"bodies\":2,\"boundsMax\":[6,2.4,3],\"boundsMin\":[-3.4,-3,0],\"buildMilliseconds\":1.5,\"edges\":15,\"error\":\"\",\"faces\":9,";
    if (with_doc) r += "\"document\":{\"format\":\"ogen-cad\",\"version\":1,\"unit\":\"m\",\"parameters\":[{\"name\":\"w\",\"expression\":\"5\"}],\"features\":[]},";
    r += "\"id\":\"part1\",\"kernel\":\"Fake Kernel\",\"ok\":true,\"solids\":2,\"unit\":\"m\",\"valid\":true,\"volume\":7.256637061}";
    (void)id;
    return r;
}

void write_cube_stl(const std::string& path) {
    std::ofstream f(path, std::ios::binary);
    char header[80] = "fake ogen";
    f.write(header, 80);
    const unsigned n = 12;
    f.write(reinterpret_cast<const char*>(&n), 4);
    const float p[8][3] = {{0, 0, 0}, {1000, 0, 0}, {1000, 1000, 0}, {0, 1000, 0}, {0, 0, 1000}, {1000, 0, 1000}, {1000, 1000, 1000}, {0, 1000, 1000}};
    const int t[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (const auto& tri : t) {
        const float normal[3] = {0, 0, 0};
        f.write(reinterpret_cast<const char*>(normal), 12);
        for (const int v : tri) f.write(reinterpret_cast<const char*>(p[v]), 12);
        const unsigned short attr = 0;
        f.write(reinterpret_cast<const char*>(&attr), 2);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::ios::sync_with_stdio(false);
    std::string project, mode = "good", name = "part";
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--project") project = argv[i + 1];
    if (const char* m = std::getenv("CEA_FAKE_OGEN_MODE")) mode = m;
    if (const char* pf = std::getenv("CEA_FAKE_OGEN_PIDFILE")) std::ofstream(pf) << FAKE_PID();
    std::string line;
    int requests = 0;
    while (std::getline(std::cin, line)) {
        ++requests;
        const std::string id = field(line, "id"), method = field(line, "method");
        const auto reply = [&](const std::string& result) { std::cout << "{\"jsonrpc\":\"2.0\",\"id\":" << (mode == "badid" ? "999" : id) << ",\"result\":" << result << "}\n" << std::flush; };
        if (mode == "silent") continue;
        if (mode == "crash" && requests >= 2) std::exit(3);
        if (mode == "garbage") {
            std::cout << "this is not json at all\n" << std::flush;
            continue;
        }
        if (mode == "flood") {
            const std::string chunk(1 << 16, 'x');
            for (int i = 0; i < 64; ++i) std::cout << chunk;   // 4 MiB with no newline
            std::cout << std::flush;
            continue;
        }
        if (method == "initialize") {
            reply("{\"engine\":\"OGEN\",\"engineVersion\":\"1.1.0\",\"protocol\":\"ogen-pai\",\"protocolVersion\":\"1.0\",\"methods\":[\"cad.create\",\"cad.export\",\"cad.get\",\"cad.set_parameter\",\"initialize\"]}");
        } else if (mode == "hang_after_create" && requests >= 3) {
            continue;
        } else if (method == "cad.create") {
            name = field(line, "name");
            reply(report(id, false));
        } else if (method == "cad.set_parameter") {
            reply(report(id, false));
        } else if (method == "cad.get") {
            reply(report(id, true));
        } else if (method == "cad.export") {
            std::string fwd = project;
            for (char& c : fwd) if (c == 0x5C) c = 0x2F;   // like the real OGEN: forward slashes (a raw backslash would not be valid JSON)
            const std::string dir = fwd + "/assets/exports";
            std::string cmd;
#if defined(_WIN32)
            std::string win = dir;
            for (char& c : win) if (c == '/') c = '\\';
            CreateDirectoryA((project + "\\assets").c_str(), nullptr);
            CreateDirectoryA(win.c_str(), nullptr);
#endif
            write_cube_stl(dir + "/" + name + ".stl");
            reply("{\"path\":\"" + dir + "/" + name + ".stl\",\"status\":\"exported\"}");
        }
    }
    return 0;
}
