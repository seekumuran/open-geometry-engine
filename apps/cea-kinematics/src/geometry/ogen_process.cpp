// The real PaiChannel: a hidden child process whose stdin/stdout are anonymous pipes. Windows only (OGEN's release is Windows-only);
// other platforms get a factory that says so. The child runs inside a Job Object with KILL_ON_JOB_CLOSE, so terminating the channel
// (or crashing the parent) also ends anything OGEN started; stderr goes to NUL; reading is done by a thread into a bounded queue so a
// silent or flooding child can never block the caller past its deadline.

#include "blackbox/geometry/ogen.hpp"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace blackbox::geometry {

#if defined(_WIN32)
namespace {

std::string last_error_text(const char* what) { return std::string(what) + " (Windows error " + std::to_string(GetLastError()) + ")"; }

std::wstring quote_arg(const std::wstring& a) {
    std::wstring q = L"\"";
    unsigned backslashes = 0;
    for (const wchar_t c : a) {
        if (c == L'\\') {
            ++backslashes;
            continue;
        }
        if (c == L'"') q.append(backslashes * 2 + 1, L'\\');
        else q.append(backslashes, L'\\');
        backslashes = 0;
        q += c;
    }
    q.append(backslashes * 2, L'\\');
    return q + L"\"";
}

class ProcessChannel final : public PaiChannel {
public:
    ProcessChannel(HANDLE process, HANDLE job, HANDLE in_write, HANDLE out_read, std::size_t max_line)
        : process_(process), job_(job), in_(in_write), out_(out_read), max_line_(max_line) {
        reader_ = std::thread([this] { read_loop(); });
    }
    ~ProcessChannel() override { terminate(); }

    bool write_line(const std::string& line) override {
        const std::lock_guard lock(in_m_);
        if (in_ == INVALID_HANDLE_VALUE) return false;
        const std::string data = line + "\n";
        std::size_t off = 0;
        while (off < data.size()) {
            DWORD n = 0;
            if (!WriteFile(in_, data.data() + off, static_cast<DWORD>(std::min<std::size_t>(data.size() - off, 1u << 16)), &n, nullptr) || n == 0) return false;
            off += n;
        }
        return true;
    }

    Read read_line(std::string& out, std::chrono::milliseconds timeout) override {
        std::unique_lock lock(m_);
        const bool ready = cv_.wait_for(lock, timeout, [&] { return !lines_.empty() || closed_ || oversize_; });
        if (!lines_.empty()) {
            out = std::move(lines_.front());
            lines_.pop_front();
            return Read::ok;
        }
        if (oversize_) return Read::oversize;
        if (closed_) return Read::closed;
        (void)ready;
        return Read::timeout;
    }

    void terminate() noexcept override {
        {
            const std::lock_guard lock(term_m_);
            if (terminated_) return;
            terminated_ = true;
        }
        if (job_ != nullptr) TerminateJobObject(job_, 1);   // the child and every process it started
        else if (process_ != nullptr) TerminateProcess(process_, 1);
        {
            const std::lock_guard lock(in_m_);
            if (in_ != INVALID_HANDLE_VALUE) CloseHandle(in_);
            in_ = INVALID_HANDLE_VALUE;
        }
        if (process_ != nullptr) WaitForSingleObject(process_, 5000);
        if (out_ != INVALID_HANDLE_VALUE) {
            CancelIoEx(out_, nullptr);
        }
        if (reader_.joinable()) reader_.join();
        if (out_ != INVALID_HANDLE_VALUE) CloseHandle(out_);
        out_ = INVALID_HANDLE_VALUE;
        if (process_ != nullptr) CloseHandle(process_);
        if (job_ != nullptr) CloseHandle(job_);
        process_ = nullptr;
        job_ = nullptr;
        {
            const std::lock_guard lock(m_);
            closed_ = true;
        }
        cv_.notify_all();
    }

private:
    void read_loop() {
        std::string pending;
        char buf[8192];
        for (;;) {
            DWORD n = 0;
            if (!ReadFile(out_, buf, sizeof buf, &n, nullptr) || n == 0) break;
            for (DWORD i = 0; i < n; ++i) {
                const char c = buf[i];
                if (c == '\n') {
                    if (!pending.empty() && pending.back() == '\r') pending.pop_back();
                    {
                        const std::lock_guard lock(m_);
                        lines_.push_back(std::move(pending));
                        if (lines_.size() > 64) lines_.pop_front();   // a flooding child cannot grow memory without bound
                    }
                    pending.clear();
                    cv_.notify_all();
                } else {
                    pending.push_back(c);
                    if (pending.size() > max_line_) {
                        {
                            const std::lock_guard lock(m_);
                            oversize_ = true;
                        }
                        cv_.notify_all();
                        return;
                    }
                }
            }
        }
        {
            const std::lock_guard lock(m_);
            closed_ = true;
        }
        cv_.notify_all();
    }

    HANDLE process_, job_, in_, out_;
    std::size_t max_line_;
    std::mutex m_, term_m_, in_m_;
    std::condition_variable cv_;
    std::deque<std::string> lines_;
    bool closed_{false}, oversize_{false}, terminated_{false};
    std::thread reader_;
};

}  // namespace

ChannelFactory process_channel_factory() {
    return [](const std::filesystem::path& exe, const std::vector<std::string>& args, const std::filesystem::path& cwd, std::size_t max_line, std::string& error) -> std::unique_ptr<PaiChannel> {
        SECURITY_ATTRIBUTES sa{sizeof sa, nullptr, TRUE};
        HANDLE in_r = nullptr, in_w = nullptr, out_r = nullptr, out_w = nullptr;
        constexpr DWORD kPipe = 1u << 20;   // a request (<= 256 KiB) always fits, so writing never blocks on a stalled child
        if (!CreatePipe(&in_r, &in_w, &sa, kPipe) || !CreatePipe(&out_r, &out_w, &sa, kPipe)) {
            error = last_error_text("cannot create pipes");
            return nullptr;
        }
        SetHandleInformation(in_w, HANDLE_FLAG_INHERIT, 0);   // the parent's ends are not inherited
        SetHandleInformation(out_r, HANDLE_FLAG_INHERIT, 0);
        HANDLE nul = CreateFileW(L"NUL", GENERIC_WRITE, FILE_SHARE_WRITE | FILE_SHARE_READ, &sa, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        const auto close_all = [&] {
            for (HANDLE h : {in_r, in_w, out_r, out_w, nul})
                if (h != nullptr && h != INVALID_HANDLE_VALUE) CloseHandle(h);
        };
        HANDLE job = CreateJobObjectW(nullptr, nullptr);
        if (job == nullptr) {
            error = last_error_text("cannot create a job object");
            close_all();
            return nullptr;
        }
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
        limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof limits);

        std::wstring cmd = quote_arg(exe.wstring());
        for (const std::string& a : args) cmd += L" " + quote_arg(std::filesystem::path(a).wstring());
        STARTUPINFOW si{};
        si.cb = sizeof si;
        si.dwFlags = STARTF_USESTDHANDLES | STARTF_USESHOWWINDOW;
        si.wShowWindow = SW_HIDE;
        si.hStdInput = in_r;
        si.hStdOutput = out_w;
        si.hStdError = nul != INVALID_HANDLE_VALUE ? nul : out_w;
        PROCESS_INFORMATION pi{};
        std::vector<wchar_t> mutable_cmd(cmd.begin(), cmd.end());
        mutable_cmd.push_back(L'\0');
        const std::wstring wd = cwd.wstring();
        if (!CreateProcessW(exe.wstring().c_str(), mutable_cmd.data(), nullptr, nullptr, TRUE, CREATE_SUSPENDED | CREATE_NO_WINDOW, nullptr, wd.empty() ? nullptr : wd.c_str(), &si, &pi)) {
            error = last_error_text("cannot start OGEN");
            CloseHandle(job);
            close_all();
            return nullptr;
        }
        if (!AssignProcessToJobObject(job, pi.hProcess)) {
            error = last_error_text("cannot contain OGEN in a job object");
            TerminateProcess(pi.hProcess, 1);
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
            CloseHandle(job);
            close_all();
            return nullptr;
        }
        ResumeThread(pi.hThread);
        CloseHandle(pi.hThread);
        CloseHandle(in_r);   // the child's ends belong to the child now
        CloseHandle(out_w);
        if (nul != INVALID_HANDLE_VALUE) CloseHandle(nul);
        return std::make_unique<ProcessChannel>(pi.hProcess, job, in_w, out_r, max_line);
    };
}

#else

ChannelFactory process_channel_factory() {
    return [](const std::filesystem::path&, const std::vector<std::string>&, const std::filesystem::path&, std::size_t, std::string& error) -> std::unique_ptr<PaiChannel> {
        error = "the OGEN adapter is only implemented and verified on Windows (OGEN's 1.1.0 release is Windows-only)";
        return nullptr;
    };
}

#endif

}  // namespace blackbox::geometry
