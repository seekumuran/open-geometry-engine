#include "recording_test_support.hpp"

namespace blackbox::recording {
using namespace testing;

namespace {
// 20 rounds x 3 topics. Timeline: round i is at kT0 + i * 100 ms; within a round the three messages share the time.
struct Fixture {
    fs::MemoryFileSystem f;
    std::vector<Message> sent;
    std::shared_ptr<RecordingReader> reader;
    Fixture() {
        sent = record_session(f, "rec-p", 20);
        reader = open_ok(f, "rec-p");
    }
    Player make() { return Player(reader); }
};
std::int64_t ms(std::int64_t n) { return n * 1'000'000; }
}  // namespace

TEST(Player, PlayEmitsRecordedMessagesInOrderWithRecordedTagsAndOriginalStamps) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.seek(kT0 - 1, c.sink());  // clamps to start: snapshot of the first round
    c.clear();
    p.play(c.sink());
    p.tick(ms(250), c.sink());  // virtual time 0..250 ms from the start
    // rounds at 0 (already in the snapshot position), 100, 200 ms: 3 + 3 messages beyond the first round
    ASSERT_FALSE(c.messages.empty());
    for (std::size_t k = 0; k < c.messages.size(); ++k) {
        const Message& m = c.messages[k];
        EXPECT_EQ(m.metadata.at("source"), "recorded");
        EXPECT_EQ(m.metadata.at("origin_source"), "simulated");  // honesty: what was recorded stays visible
        EXPECT_EQ(m.metadata.at("recording"), "rec-p");
        EXPECT_EQ(c.mandatory[k], false);
        const Message& orig = fx.sent[3 + k];  // the first round was emitted by the snapshot
        EXPECT_EQ(m.timestamp_ns, orig.timestamp_ns);
        EXPECT_EQ(m.receive_ns, orig.receive_ns);
        EXPECT_EQ(m.sequence, orig.sequence);
        EXPECT_EQ(m.topic, orig.topic);
    }
    EXPECT_EQ(c.messages.size(), 6u);
    EXPECT_EQ(p.status().state, PlayState::playing);
}

TEST(Player, PauseStopsEmissionAndPlayResumesWithoutLossOrRepeat) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.stop(c.sink());
    c.clear();
    p.play(c.sink());
    p.tick(ms(450), c.sink());
    const std::size_t before = c.messages.size();
    p.pause();
    p.tick(ms(5000), c.sink());
    EXPECT_EQ(c.messages.size(), before);  // paused: time does not advance
    p.play(c.sink());
    p.tick(ms(100), c.sink());
    // concatenated output is exactly a contiguous run of the recording
    std::vector<std::uint64_t> seq;
    for (const Message& m : c.messages) seq.push_back(m.sequence);
    for (std::size_t k = 1; k < c.messages.size(); ++k) EXPECT_GE(c.messages[k].receive_ns, c.messages[k - 1].receive_ns);
    EXPECT_EQ(c.messages.size(), 15u);  // rounds 1..4 within 450 ms, then round 5 after resuming for 100 ms
}

TEST(Player, SpeedScalesPlaybackAndOnlyListedSpeedsAreAccepted) {
    Fixture fx;
    for (const double s : {0.5, 1.0, 4.0}) {
        Player p = fx.make();
        Capture c;
        p.stop(c.sink());
        c.clear();
        ASSERT_TRUE(p.set_speed(s));
        p.play(c.sink());
        p.tick(ms(400), c.sink());
        const auto rounds = static_cast<std::size_t>(4 * s);  // rounds 1.. with t <= 400*s ms (round 0 was in the snapshot)
        EXPECT_EQ(c.messages.size(), std::min<std::size_t>(rounds, 19) * 3) << "speed " << s;
    }
    Player p = fx.make();
    for (const double bad : {0.0, -1.0, 3.0, 100.0, std::nan("")}) EXPECT_FALSE(p.set_speed(bad));
    EXPECT_EQ(p.status().speed, 1.0);
    EXPECT_TRUE(p.set_speed(0.1));
    EXPECT_TRUE(p.set_speed(16.0));
}

TEST(Player, SeekEmitsASnapshotOfEveryTopicAndBumpsTheEpoch) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    const std::uint64_t e0 = p.status().epoch;
    p.seek(kT0 + 1'050'000'000, c.sink());  // between round 10 (1000 ms) and round 11
    EXPECT_EQ(p.status().epoch, e0 + 1);
    EXPECT_EQ(p.status().position_ns, kT0 + 1'050'000'000);
    ASSERT_FALSE(c.messages.empty());
    for (bool m : c.mandatory) EXPECT_TRUE(m);
    // the lidar contributes exactly one (the latest) message; scalars carry history for plots
    std::size_t lidar = 0, a = 0, b = 0;
    std::uint64_t last_lidar = 0;
    for (const Message& m : c.messages) {
        if (m.topic == "/rover-1/lidar") {
            ++lidar;
            last_lidar = m.sequence;
        }
        if (m.topic == "/d1/a") ++a;
        if (m.topic == "/d2/b") ++b;
        EXPECT_LE(m.receive_ns, kT0 + 1'050'000'000);  // nothing from the future
    }
    EXPECT_EQ(lidar, 1u);
    EXPECT_EQ(last_lidar, 11u);  // round index 10
    EXPECT_EQ(a, 11u);
    EXPECT_EQ(b, 11u);
    for (std::size_t k = 1; k < c.messages.size(); ++k) EXPECT_GE(c.messages[k].receive_ns, c.messages[k - 1].receive_ns);  // recorded order
    // playing on from here continues with round 11 (nothing repeated, nothing skipped)
    c.clear();
    p.play(c.sink());
    p.tick(ms(60), c.sink());  // virtual time reaches 1110 ms
    ASSERT_EQ(c.messages.size(), 3u);
    EXPECT_EQ(c.messages[0].sequence, 12u);
}

TEST(Player, SeekClampsToTheRecordedRange) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.seek(kT0 - ms(5000), c.sink());
    EXPECT_EQ(p.status().position_ns, kT0);
    p.seek(kT0 + ms(99999), c.sink());
    EXPECT_EQ(p.status().position_ns, kT0 + 19 * kStep);
    EXPECT_EQ(p.status().next_index, 60u);
}

TEST(Player, SteppingMovesOneRecordedTimeAtATime) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.stop(c.sink());
    c.clear();
    p.step(+1, c.sink());  // the next distinct time after the start snapshot is round 1
    EXPECT_EQ(p.status().state, PlayState::paused);
    EXPECT_EQ(p.status().position_ns, kT0 + kStep);
    ASSERT_EQ(c.messages.size(), 3u);
    EXPECT_EQ(c.messages[0].sequence, 2u);
    p.step(+1, c.sink());
    EXPECT_EQ(p.status().position_ns, kT0 + 2 * kStep);
    c.clear();
    p.step(-1, c.sink());  // back to round 1: a snapshot of the state at that time
    EXPECT_EQ(p.status().position_ns, kT0 + kStep);
    EXPECT_EQ(p.status().state, PlayState::paused);
    bool saw_lidar = false;
    for (const Message& m : c.messages)
        if (m.topic == "/rover-1/lidar") {
            saw_lidar = true;
            EXPECT_EQ(m.sequence, 2u);
        }
    EXPECT_TRUE(saw_lidar);
    p.step(-1, c.sink());
    p.step(-1, c.sink());  // at the beginning stepping back stays at the beginning
    EXPECT_EQ(p.status().position_ns, kT0);
    p.jump_end(c.sink());
    p.step(+1, c.sink());  // at the end stepping forward stays at the end
    EXPECT_EQ(p.status().position_ns, kT0 + 19 * kStep);
}

TEST(Player, EndOfRecordingIsReportedAndPlayRestarts) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.stop(c.sink());
    c.clear();
    p.set_speed(16.0);
    p.play(c.sink());
    p.tick(ms(1000), c.sink());  // 16 s of recording time
    EXPECT_EQ(p.status().state, PlayState::ended);
    EXPECT_EQ(p.status().position_ns, kT0 + 19 * kStep);
    EXPECT_EQ(c.messages.size(), 57u);  // everything after the start snapshot
    c.clear();
    p.tick(ms(1000), c.sink());
    EXPECT_TRUE(c.messages.empty());  // ended: nothing more
    p.play(c.sink());                 // play at the end starts over
    EXPECT_EQ(p.status().state, PlayState::playing);
    EXPECT_EQ(p.status().position_ns, kT0);
    p.jump_begin(c.sink());
    EXPECT_EQ(p.status().position_ns, kT0);
    p.jump_end(c.sink());
    EXPECT_EQ(p.status().state, PlayState::ended);
}

TEST(Player, ReplayIsDeterministic) {
    Fixture fx;
    auto run = [&] {
        Player p = fx.make();
        Capture c;
        p.stop(c.sink());
        p.set_speed(2.0);
        p.play(c.sink());
        for (int k = 0; k < 7; ++k) p.tick(ms(53) + k, c.sink());
        p.seek(kT0 + ms(900), c.sink());
        p.play(c.sink());
        for (int k = 0; k < 5; ++k) p.tick(ms(31), c.sink());
        p.step(-1, c.sink());
        p.step(+1, c.sink());
        std::vector<std::vector<std::byte>> out;
        for (const Message& m : c.messages) out.push_back(robotics::encode(m));
        return std::make_pair(out, p.status().position_ns);
    };
    EXPECT_EQ(run(), run());
}

TEST(Player, ARefusingSinkMakesPlaybackWaitInsteadOfSkipping) {
    Fixture fx;
    Player p = fx.make();
    Capture c;
    p.stop(c.sink());
    c.clear();
    p.play(c.sink());
    c.accept = false;  // the consumer is full
    p.tick(ms(1000), c.sink());
    EXPECT_TRUE(c.messages.empty());
    EXPECT_LE(p.status().position_ns, kT0 + kStep);  // the playhead does not run away from undelivered data
    EXPECT_EQ(p.status().next_index, 3u);
    c.accept = true;
    p.tick(ms(150), c.sink());
    ASSERT_GE(c.messages.size(), 3u);
    EXPECT_EQ(c.messages[0].sequence, 2u);  // nothing was skipped: the first undelivered message comes first
    for (std::size_t k = 1; k < c.messages.size(); ++k) EXPECT_GE(c.messages[k].receive_ns, c.messages[k - 1].receive_ns);
}

TEST(Player, EmptyRecordingPlaysSeeksAndStepsSafely) {
    fs::MemoryFileSystem f;
    {
        Recorder rec(f, {}, fixed_clock_ms);
        ASSERT_TRUE(std::holds_alternative<std::string>(rec.start("rec-e", "", "farm-a")));
        ASSERT_TRUE(std::holds_alternative<SessionInfo>(rec.stop()));
    }
    Player p(open_ok(f, "rec-e"));
    Capture c;
    p.play(c.sink());
    p.tick(ms(100), c.sink());
    EXPECT_EQ(p.status().state, PlayState::ended);
    p.seek(12345, c.sink());
    p.step(+1, c.sink());
    p.step(-1, c.sink());
    p.jump_end(c.sink());
    p.jump_begin(c.sink());
    EXPECT_TRUE(c.messages.empty());
    EXPECT_EQ(p.status().message_count, 0u);
}

TEST(Player, CorruptRecordPausesPlaybackWithAnErrorAndSeekRecovers) {
    Fixture fx;
    std::uint64_t victim = fx.reader->locator(9).offset + 24;
    {
        std::shared_ptr<storage::LogStorage> h;
        fx.reader.reset();
        ASSERT_FALSE(fx.f.open("rec-p.cear", false, h));
        std::byte b[1];
        std::size_t got = 0;
        ASSERT_FALSE(h->read_at(victim, b, got));
        b[0] ^= std::byte{0xFF};
        ASSERT_FALSE(h->write_at(victim, b));
    }
    Player p(open_ok(fx.f, "rec-p"), PlayerOptions{3, 512});  // short snapshot history: the damaged message is outside it after the seek
    Capture c;
    p.stop(c.sink());
    p.play(c.sink());
    p.tick(ms(5000), c.sink());
    EXPECT_EQ(p.status().state, PlayState::paused);
    EXPECT_FALSE(p.status().error.empty());
    EXPECT_EQ(p.status().next_index, 9u);  // stopped at the damaged message, did not skip it silently
    p.play(c.sink());
    EXPECT_NE(p.status().state, PlayState::playing);  // refuses to resume over the damage
    p.seek(kT0 + 15 * kStep, c.sink());                // moving past it clears the error
    EXPECT_TRUE(p.status().error.empty());
}

}  // namespace blackbox::recording
