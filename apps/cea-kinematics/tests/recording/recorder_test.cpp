#include "recording_test_support.hpp"

namespace blackbox::recording {
using namespace testing;

namespace {
void flip_byte(fs::FileSystem& f, const std::string& name, std::uint64_t offset) {
    std::shared_ptr<storage::LogStorage> h;
    ASSERT_FALSE(f.open(name, false, h));
    std::byte b[1];
    std::size_t got = 0;
    ASSERT_FALSE(h->read_at(offset, b, got));
    b[0] ^= std::byte{0xFF};
    ASSERT_FALSE(h->write_at(offset, b));
}
std::uint64_t file_size(fs::FileSystem& f, const std::string& name) {
    std::shared_ptr<storage::LogStorage> h;
    EXPECT_FALSE(f.open(name, false, h));
    std::uint64_t s = 0;
    EXPECT_FALSE(h->size(s));
    return s;
}
}  // namespace

TEST(RecordingFormat, SessionIdsAreStrictlyValidated) {
    for (const char* ok : {"rec-20261212-101500-000", "a", "0", "abc-123"}) EXPECT_TRUE(valid_session_id(ok)) << ok;
    for (const char* bad : {"", "-abc", "../x", "a/b", "a\\b", "a.b", "A", "a b", "a\n", "rec-%s", "a:b", "x\x01"}) EXPECT_FALSE(valid_session_id(bad)) << bad;
    EXPECT_FALSE(valid_session_id(std::string(49, 'a')));
    EXPECT_TRUE(valid_session_id(std::string(48, 'a')));
    fs::MemoryFileSystem f;
    for (const char* bad : {"../etc/passwd", "a/b", "C:\\x", "", "A"}) {
        auto r = RecordingReader::open(f, bad);
        ASSERT_TRUE(std::holds_alternative<std::error_code>(r)) << bad;
        EXPECT_EQ(std::get<std::error_code>(r), RecordingErrc::invalid_argument) << bad;
    }
}

TEST(RecordingFormat, PayloadEncodingsRoundTripAndRejectGarbage) {
    SessionInfo s;
    s.id = "abc";
    s.label = "label";
    s.tenant = "t";
    s.created_unix_ms = 123;
    s.writer = "w";
    SessionInfo back;
    ASSERT_TRUE(decode_session(encode_session(s), back));
    EXPECT_EQ(back.label, "label");
    EXPECT_FALSE(decode_session(std::span<const std::byte>(encode_session(s).data(), 3), back));
    std::vector<Locator> idx{{1, 16, 0}, {2, 99, 1}};
    std::vector<Locator> idx2;
    ASSERT_TRUE(decode_index(encode_index(idx), idx2));
    EXPECT_EQ(idx2.size(), 2u);
    ByteWriter huge;
    huge.u64(~0ull);  // a claimed entry count the payload cannot hold must not allocate
    EXPECT_FALSE(decode_index(huge.data(), idx2));
}

TEST(Recorder, StartStopRoundTripsEveryMessageExactly) {
    fs::MemoryFileSystem f;
    const auto sent = record_session(f, "rec-a", 20);
    auto r = open_ok(f, "rec-a");
    ASSERT_TRUE(r);
    const SessionInfo& i = r->info();
    EXPECT_EQ(i.state, SessionState::finalized);
    EXPECT_EQ(i.version, kFormatVersion);
    EXPECT_EQ(i.message_count, 60u);
    EXPECT_EQ(i.dropped, 0u);
    EXPECT_EQ(i.label, "test");
    EXPECT_EQ(i.tenant, "farm-a");
    EXPECT_EQ(i.start_ns, kT0);
    EXPECT_EQ(i.end_ns, kT0 + 19 * kStep);
    ASSERT_EQ(i.topics.size(), 3u);
    for (const TopicDef& t : i.topics) EXPECT_EQ(t.count, 20u);
    ASSERT_EQ(r->message_count(), sent.size());
    for (std::size_t k = 0; k < sent.size(); ++k) {
        auto m = r->read(k);
        ASSERT_TRUE(std::holds_alternative<Message>(m)) << k;
        EXPECT_TRUE(same(std::get<Message>(m), sent[k])) << "message " << k;  // fields, blob, timestamps, sequence, metadata
    }
}

TEST(Recorder, PreservesBinaryPayloadsAndAllTimestamps) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-bin", "", "farm-a")));
    Message big = cloud_at(3, 20'000);  // 320 kB
    big.receive_ns += 7;                // receive time differs from device time
    big.timestamp_ns -= 13;
    ASSERT_TRUE(rec.offer(topic_of(big), big));
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
    auto r = open_ok(f, "rec-bin");
    auto m = std::get<Message>(r->read(0));
    EXPECT_EQ(*m.blob, *big.blob);
    EXPECT_EQ(m.timestamp_ns, big.timestamp_ns);
    EXPECT_EQ(m.receive_ns, big.receive_ns);
    EXPECT_EQ(m.sequence, big.sequence);
}

TEST(Recorder, KeepsArrivalOrderAndAMonotonicTimeline) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-ord", "", "farm-a")));
    // receive times go backwards once (a clock step): the timeline must not, and the original stamp must survive
    const std::int64_t recv[] = {10, 20, 15, 30, 30, 25};
    std::vector<Message> sent;
    for (int k = 0; k < 6; ++k) {
        Message m = scalar_at("d1", "/d1/a", k, k);
        m.receive_ns = kT0 + recv[k];
        sent.push_back(m);
        ASSERT_TRUE(rec.offer(topic_of(m), m));
    }
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
    auto r = open_ok(f, "rec-ord");
    std::int64_t prev = 0;
    for (std::size_t k = 0; k < 6; ++k) {
        const std::int64_t t = r->locator(k).timeline_ns;
        EXPECT_GE(t, prev);
        prev = t;
        auto m = std::get<Message>(r->read(k));
        EXPECT_EQ(m.sequence, sent[k].sequence);          // arrival order
        EXPECT_EQ(m.receive_ns, sent[k].receive_ns);      // original stamp untouched
    }
    EXPECT_EQ(r->locator(2).timeline_ns, kT0 + 20);       // clamped
    EXPECT_EQ(r->locator(5).timeline_ns, kT0 + 30);
}

TEST(Recorder, OnlyOneSessionAtATimeAndNoOverwrite) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-x", "", "farm-a")));
    EXPECT_EQ(std::get<std::error_code>(rec.start("rec-y", "", "farm-a")), RecordingErrc::already_recording);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
    EXPECT_EQ(std::get<std::error_code>(rec.stop()), RecordingErrc::not_recording);
    EXPECT_EQ(std::get<std::error_code>(rec.start("rec-x", "", "farm-a")), RecordingErrc::already_exists);  // never overwrites
    EXPECT_EQ(std::get<std::error_code>(rec.start("../evil", "", "farm-a")), RecordingErrc::invalid_argument);
    EXPECT_EQ(std::get<std::error_code>(rec.start("ok", "", "")), RecordingErrc::invalid_argument);
    EXPECT_FALSE(rec.offer({"/t", "Scalar", "d", "farm-a"}, scalar_at("d", "/t", 0, 0)));  // idle recorder refuses
}

TEST(Recorder, EmptyRecordingFinalizesAndOpens) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-empty", "", "farm-a")));
    auto s = rec.stop();
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(s));
    auto r = open_ok(f, "rec-empty");
    EXPECT_EQ(r->info().state, SessionState::finalized);
    EXPECT_EQ(r->info().message_count, 0u);
    EXPECT_EQ(r->message_count(), 0u);
}

TEST(Recorder, FullQueueDropsAreCountedMarkedInTheFileAndNeverBlockThePublisher) {
    GatedFileSystem gfs;
    RecorderOptions opt;
    opt.max_queue_messages = 4;
    Recorder rec(gfs, opt, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-bp", "", "farm-a")));
    gfs.gate.close();  // the disk "stalls"
    // let the writer pick up a first item and block inside write_at, so the queue then fills deterministically
    Message first = scalar_at("d1", "/d1/a", 0, 0);
    ASSERT_TRUE(rec.offer(topic_of(first), first));
    while (gfs.gate.waiting() == 0) std::this_thread::yield();
    int accepted = 0, refused = 0;
    for (int k = 1; k <= 100; ++k) {  // all 100 offers return immediately although the writer is stuck
        Message m = scalar_at("d1", "/d1/a", k, k);
        (rec.offer(topic_of(m), m) ? accepted : refused)++;
    }
    EXPECT_EQ(accepted, 4);
    EXPECT_EQ(refused, 96);
    RecorderStatus s = rec.status();
    EXPECT_EQ(s.state, RecorderState::degraded);
    EXPECT_EQ(s.dropped, 96u);
    EXPECT_EQ(s.queue_depth, 4u);
    EXPECT_EQ(s.max_queue_depth, 4u);
    gfs.gate.open();
    auto done = rec.stop();
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(done));
    const SessionInfo& i = std::get<SessionInfo>(done);
    EXPECT_EQ(i.message_count + i.dropped, 101u);  // nothing disappeared silently: written + dropped == offered
    EXPECT_EQ(i.dropped, 96u);
    ASSERT_FALSE(i.gaps.empty());
    EXPECT_EQ(i.gaps.front().reason, "recorder queue full");
    auto r = open_ok(gfs, "rec-bp");  // the file itself carries the gap record
    EXPECT_EQ(r->info().dropped, 96u);
    EXPECT_EQ(r->info().message_count, 5u);
}

TEST(Recorder, ByteLimitedQueueAlsoDropsExplicitly) {
    GatedFileSystem gfs;
    RecorderOptions opt;
    opt.max_queue_bytes = 3000;
    Recorder rec(gfs, opt, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-by", "", "farm-a")));
    gfs.gate.close();
    Message m0 = cloud_at(0, 500);  // 8 kB blob alone exceeds the byte budget
    EXPECT_FALSE(rec.offer(topic_of(m0), m0));
    EXPECT_EQ(rec.status().dropped, 1u);
    EXPECT_EQ(rec.status().state, RecorderState::degraded);
    gfs.gate.open();
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
}

TEST(Recorder, SessionSizeLimitIsReportedNotSilent) {
    fs::MemoryFileSystem f;
    RecorderOptions opt;
    opt.max_session_bytes = 4000;
    Recorder rec(f, opt, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-lim", "", "farm-a")));
    std::uint64_t refused = 0;
    for (int k = 0; k < 50; ++k) {
        Message m = cloud_at(k, 100);
        if (!rec.offer(topic_of(m), m)) ++refused;
        rec.wait_flushed(std::chrono::seconds(5));
    }
    EXPECT_GT(refused, 0u);
    EXPECT_EQ(rec.status().state, RecorderState::degraded);
    auto s = rec.stop();
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(s));
    EXPECT_EQ(std::get<SessionInfo>(s).dropped, refused);
    EXPECT_EQ(std::get<SessionInfo>(s).gaps.front().reason, "session size limit reached");
}

TEST(Recorder, DiskWriteFailureStopsTheRecorderLoudlyAndLeavesARecoverableFile) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-fail", "", "farm-a")));
    for (int k = 0; k < 5; ++k) {  // five messages reach the disk
        Message m = scalar_at("d1", "/d1/a", k, k);
        ASSERT_TRUE(rec.offer(topic_of(m), m));
        ASSERT_TRUE(rec.wait_flushed(std::chrono::seconds(10)));
    }
    f.set_write_budget(0);  // storage exhausted / disk gone: every further write fails
    Message m = scalar_at("d1", "/d1/a", 5, 5);
    EXPECT_TRUE(rec.offer(topic_of(m), m));
    EXPECT_TRUE(rec.wait_flushed(std::chrono::seconds(10)));
    const RecorderStatus s = rec.status();
    EXPECT_EQ(s.state, RecorderState::failed);
    EXPECT_FALSE(s.last_error.empty());
    Message after = scalar_at("d1", "/d1/a", 6, 6);
    EXPECT_FALSE(rec.offer(topic_of(after), after));  // refused and counted, never pretended
    EXPECT_GE(rec.status().dropped, 1u);
    auto stopped = rec.stop();
    ASSERT_TRUE(std::holds_alternative<std::error_code>(stopped));
    EXPECT_EQ(std::get<std::error_code>(stopped), RecordingErrc::failed);
    f.set_write_budget(-1);
    auto r = open_ok(f, "rec-fail");  // what reached the disk is still readable
    ASSERT_TRUE(r);
    EXPECT_EQ(r->info().state, SessionState::recovered);
    EXPECT_EQ(r->info().message_count, 5u);
}

TEST(Recorder, StartFailsCleanlyWhenTheDiskRefusesTheHeader) {
    fs::MemoryFileSystem f;
    f.set_write_budget(0);
    Recorder rec(f, {}, fixed_clock_ms);
    auto s = rec.start("rec-nodisk", "", "farm-a");
    ASSERT_TRUE(std::holds_alternative<std::error_code>(s));
    EXPECT_FALSE(f.exists("rec-nodisk.cear"));  // no half-created session left behind
    EXPECT_FALSE(rec.active());
}

TEST(Recorder, InterruptedRecordingIsRecoveredByScanning) {
    fs::MemoryFileSystem f;
    Recorder rec(f, {}, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-crash", "crash", "farm-a")));
    std::vector<Message> sent;
    for (int k = 0; k < 20; ++k) {
        Message m = k % 2 ? scalar_at("d1", "/d1/a", k, k) : cloud_at(k, 32);
        sent.push_back(m);
        ASSERT_TRUE(rec.offer(topic_of(m), m));
    }
    ASSERT_TRUE(rec.wait_flushed(std::chrono::seconds(10)));
    const auto crashed = f.snapshot();  // exactly what a process killed now would leave: no summary, index or footer
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
    auto r = open_ok(*crashed, "rec-crash");
    ASSERT_TRUE(r);
    EXPECT_EQ(r->info().state, SessionState::recovered);
    EXPECT_EQ(r->info().message_count, 20u);
    EXPECT_EQ(r->info().label, "crash");
    for (std::size_t k = 0; k < 20; ++k) EXPECT_TRUE(same(std::get<Message>(r->read(k)), sent[k]));
    // and a tail cut in the middle of the last record loses only that record
    std::shared_ptr<storage::LogStorage> h;
    ASSERT_FALSE(crashed->open("rec-crash.cear", false, h));
    std::uint64_t size = 0;
    ASSERT_FALSE(h->size(size));
    ASSERT_FALSE(h->truncate(size - 3));
    h.reset();
    r.reset();
    auto cut = open_ok(*crashed, "rec-crash");
    EXPECT_EQ(cut->info().message_count, 19u);
    EXPECT_EQ(cut->info().state, SessionState::recovered);
}

TEST(Recorder, DamagedFooterFallsBackToScanning) {
    fs::MemoryFileSystem f;
    record_session(f, "rec-foot", 5);
    flip_byte(f, "rec-foot.cear", file_size(f, "rec-foot.cear") - 12);  // inside the footer checksum
    auto r = open_ok(f, "rec-foot");
    ASSERT_TRUE(r);
    EXPECT_EQ(r->info().state, SessionState::recovered);
    EXPECT_EQ(r->info().message_count, 15u);  // every message record is intact
}

TEST(Recorder, CorruptMessageRecordIsDetectedOnReadAndOthersStayReadable) {
    fs::MemoryFileSystem f;
    record_session(f, "rec-bad", 5);
    std::uint64_t victim = 0;
    {
        auto r = open_ok(f, "rec-bad");
        victim = r->locator(7).offset + 20;  // inside message 7's payload
    }
    flip_byte(f, "rec-bad.cear", victim);
    auto r = open_ok(f, "rec-bad");
    ASSERT_TRUE(r);
    auto bad = r->read(7);
    ASSERT_TRUE(std::holds_alternative<std::error_code>(bad));
    EXPECT_EQ(std::get<std::error_code>(bad), RecordingErrc::corrupt);
    EXPECT_TRUE(std::holds_alternative<Message>(r->read(6)));
    EXPECT_TRUE(std::holds_alternative<Message>(r->read(8)));
}

TEST(Recorder, NonRecordingAndUnsupportedFilesAreRejectedSafely) {
    fs::MemoryFileSystem f;
    auto put = [&](const std::string& name, std::vector<std::byte> bytes) {
        std::shared_ptr<storage::LogStorage> h;
        ASSERT_FALSE(f.open(name, true, h));
        if (!bytes.empty()) ASSERT_FALSE(h->write_at(0, bytes));
    };
    put("empty.cear", {});
    put("garbage.cear", std::vector<std::byte>(100, std::byte{0x42}));
    std::vector<std::byte> v2 = file_header();
    v2[8] = std::byte{2};  // version 2
    put("future.cear", v2);
    put("headeronly.cear", file_header());
    for (const char* id : {"empty", "garbage"}) {
        auto r = RecordingReader::open(f, id);
        ASSERT_TRUE(std::holds_alternative<std::error_code>(r)) << id;
        EXPECT_EQ(std::get<std::error_code>(r), RecordingErrc::bad_format) << id;
    }
    EXPECT_EQ(std::get<std::error_code>(RecordingReader::open(f, "future")), RecordingErrc::unsupported_version);
    auto h = RecordingReader::open(f, "headeronly");  // valid header, no session record: opens as an empty recovered session
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(h));
    EXPECT_EQ(std::get<std::shared_ptr<RecordingReader>>(h)->message_count(), 0u);
    EXPECT_EQ(std::get<std::error_code>(RecordingReader::open(f, "missing")), RecordingErrc::not_found);
    RecordingStore store(f);
    const auto listed = store.list();  // listing skips what is not a session and never throws
    ASSERT_EQ(listed.size(), 1u);
    EXPECT_EQ(listed[0].id, "headeronly");
}

TEST(Recorder, EveryByteOfAFileCanBeCorruptedWithoutCrashingTheReader) {
    fs::MemoryFileSystem f;
    record_session(f, "rec-fuzz", 2);
    const std::uint64_t size = file_size(f, "rec-fuzz.cear");
    for (std::uint64_t at = 0; at < size; at += 3) {
        const auto copy = f.snapshot();
        flip_byte(*copy, "rec-fuzz.cear", at);
        auto r = RecordingReader::open(*copy, "rec-fuzz");
        if (!std::holds_alternative<std::shared_ptr<RecordingReader>>(r)) continue;
        auto reader = std::get<std::shared_ptr<RecordingReader>>(r);
        for (std::size_t k = 0; k < reader->message_count(); ++k) (void)reader->read(k);  // may fail with `corrupt`, must not crash
    }
}

TEST(Recorder, SessionsSurviveARestartOnRealDisk) {
    TempDir dir("restart");
    std::vector<Message> sent;
    {
        fs::DirectoryFileSystem disk(dir.path);
        sent = record_session(disk, "rec-disk", 10);
    }  // everything destroyed: the "application" exits
    fs::DirectoryFileSystem disk(dir.path);  // a new process opens the same directory
    RecordingStore store(disk);
    const auto sessions = store.list();
    ASSERT_EQ(sessions.size(), 1u);
    EXPECT_EQ(sessions[0].id, "rec-disk");
    EXPECT_EQ(sessions[0].message_count, 30u);
    EXPECT_EQ(sessions[0].state, SessionState::finalized);
    auto r = open_ok(disk, "rec-disk");
    ASSERT_TRUE(r);
    for (std::size_t k = 0; k < sent.size(); ++k) EXPECT_TRUE(same(std::get<Message>(r->read(k)), sent[k]));
}

TEST(Recorder, LargePointCloudsRecordWithoutLoss) {
    fs::MemoryFileSystem f;
    RecorderOptions opt;
    Recorder rec(f, opt, fixed_clock_ms);
    ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-big", "", "farm-a")));
    for (int k = 0; k < 30; ++k) {
        Message m = cloud_at(k, 100'000);  // 1.6 MB each
        ASSERT_TRUE(rec.offer(topic_of(m), m));
        ASSERT_TRUE(rec.wait_flushed(std::chrono::seconds(30)));
    }
    auto s = rec.stop();
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(s));
    EXPECT_EQ(std::get<SessionInfo>(s).message_count, 30u);
    EXPECT_GT(std::get<SessionInfo>(s).file_bytes, 30u * 1'600'000u);
    auto r = open_ok(f, "rec-big");
    auto m = std::get<Message>(r->read(17));
    EXPECT_EQ(m.blob->size(), 1'600'000u);
}

}  // namespace blackbox::recording
