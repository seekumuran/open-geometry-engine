#pragma once

#include "blackbox/recording/player.hpp"
#include "blackbox/recording/recorder.hpp"
#include "blackbox/recording/reader.hpp"
#include "blackbox/recording/service.hpp"
#include "blackbox/storage/lsm/file_system.hpp"

#include <gtest/gtest.h>

#include <algorithm>

#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <mutex>

namespace blackbox::recording::testing {

namespace fs = storage::lsm;
using robotics::Message;
using robotics::TopicInfo;

inline constexpr std::int64_t kT0 = 1'800'000'000'000'000'000;
inline constexpr std::int64_t kStep = 100'000'000;  // 100 ms

inline std::int64_t fixed_clock_ms() { return 1'800'000'000'000; }

inline Message scalar_at(const std::string& device, const std::string& topic, std::int64_t i, double v, std::int64_t recv_offset = 0) {
    Message m = robotics::make_scalar(device, topic, "f", kT0 + i * kStep, v, "u");
    m.receive_ns = kT0 + i * kStep + recv_offset;
    m.sequence = static_cast<std::uint64_t>(i + 1);
    m.metadata["source"] = "simulated";
    return m;
}

inline Message cloud_at(std::int64_t i, std::size_t points) {
    std::vector<float> xyzi(points * 4);
    for (std::size_t p = 0; p < xyzi.size(); ++p) xyzi[p] = static_cast<float>((p * 7 + static_cast<std::size_t>(i)) % 251) * 0.1f;
    Message m = robotics::make_point_cloud_xyzi("rover-1", "/rover-1/lidar", "rover_lidar", kT0 + i * kStep, xyzi);
    m.receive_ns = kT0 + i * kStep;
    m.sequence = static_cast<std::uint64_t>(i + 1);
    m.metadata["source"] = "simulated";
    return m;
}

inline TopicInfo topic_of(const Message& m, const std::string& tenant = "farm-a") { return {m.topic, m.schema, m.device_id, tenant}; }

inline bool same(const Message& a, const Message& b) { return robotics::encode(a) == robotics::encode(b); }

/// Records `count` rounds of {scalar /d1/a, scalar /d2/b, 64-point lidar} (receive times strictly increasing, 100 ms apart
/// per round) into `fs` as session `id`, and returns the messages in the order they were offered.
inline std::vector<Message> record_session(fs::FileSystem& filesystem, const std::string& id, int count, RecorderOptions opt = {}) {
    Recorder rec(filesystem, opt, fixed_clock_ms);
    auto s = rec.start(id, "test", "farm-a");
    EXPECT_TRUE(std::holds_alternative<std::string>(s)) << (std::holds_alternative<std::error_code>(s) ? std::get<std::error_code>(s).message() : "");
    std::vector<Message> sent;
    for (int i = 0; i < count; ++i) {
        for (Message m : {scalar_at("d1", "/d1/a", i, i * 1.5), scalar_at("d2", "/d2/b", i, -i * 2.0), cloud_at(i, 64)}) {
            EXPECT_TRUE(rec.offer(topic_of(m), m));
            sent.push_back(m);
        }
        EXPECT_TRUE(rec.wait_flushed(std::chrono::seconds(10)));  // keeps queue depth tiny, so nothing is dropped
    }
    auto r = rec.stop();
    EXPECT_TRUE(std::holds_alternative<SessionInfo>(r));
    return sent;
}

inline std::shared_ptr<RecordingReader> open_ok(fs::FileSystem& filesystem, const std::string& id) {
    auto r = RecordingReader::open(filesystem, id);
    EXPECT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(r)) << (std::holds_alternative<std::error_code>(r) ? std::get<std::error_code>(r).message() : "");
    return std::holds_alternative<std::shared_ptr<RecordingReader>>(r) ? std::get<std::shared_ptr<RecordingReader>>(r) : nullptr;
}

/// Collects what a Player emits.
struct Capture {
    std::vector<Message> messages;
    std::vector<bool> mandatory;
    bool accept{true};
    Player::Sink sink() {
        return [this](Message&& m, bool mand) {
            if (!mand && !accept) return false;
            messages.push_back(std::move(m));
            mandatory.push_back(mand);
            return true;
        };
    }
    void clear() {
        messages.clear();
        mandatory.clear();
    }
};

/// A FileSystem whose files can be made to block in write_at (to hold the recorder's writer thread).
class GatedFileSystem final : public fs::FileSystem {
public:
    class Gate {
    public:
        void close() {
            const std::lock_guard l(m_);
            open_ = false;
        }
        void open() {
            {
                const std::lock_guard l(m_);
                open_ = true;
            }
            cv_.notify_all();
        }
        void wait() {
            std::unique_lock l(m_);
            ++waiting_;
            cv_.wait(l, [&] { return open_; });
            --waiting_;
        }
        [[nodiscard]] int waiting() {
            const std::lock_guard l(m_);
            return waiting_;
        }

    private:
        std::mutex m_;
        std::condition_variable cv_;
        bool open_{true};
        int waiting_{0};
    };

    Gate gate;
    fs::MemoryFileSystem inner;

    std::error_code open(const std::string& name, bool create, std::shared_ptr<storage::LogStorage>& out) override {
        std::shared_ptr<storage::LogStorage> raw;
        if (auto ec = inner.open(name, create, raw)) return ec;
        out = std::make_shared<Wrapper>(std::move(raw), gate);
        return {};
    }
    std::error_code remove(const std::string& n) override { return inner.remove(n); }
    std::error_code rename(const std::string& a, const std::string& b) override { return inner.rename(a, b); }
    std::error_code list(std::vector<std::string>& n) override { return inner.list(n); }
    bool exists(const std::string& n) override { return inner.exists(n); }

private:
    class Wrapper final : public storage::LogStorage {
    public:
        Wrapper(std::shared_ptr<storage::LogStorage> s, Gate& g) : s_(std::move(s)), g_(g) {}
        std::error_code read_at(std::uint64_t o, std::span<std::byte> out, std::size_t& r) override { return s_->read_at(o, out, r); }
        std::error_code write_at(std::uint64_t o, std::span<const std::byte> d) override {
            g_.wait();
            return s_->write_at(o, d);
        }
        std::error_code size(std::uint64_t& o) override { return s_->size(o); }
        std::error_code truncate(std::uint64_t s) override { return s_->truncate(s); }
        std::error_code sync() override { return s_->sync(); }

    private:
        std::shared_ptr<storage::LogStorage> s_;
        Gate& g_;
    };
};

/// A unique empty directory removed on destruction.
struct TempDir {
    std::filesystem::path path;
    explicit TempDir(const std::string& tag) {
        path = std::filesystem::temp_directory_path() / ("cea-rec-" + tag + "-" + std::to_string(reinterpret_cast<std::uintptr_t>(this)));
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

}  // namespace blackbox::recording::testing
