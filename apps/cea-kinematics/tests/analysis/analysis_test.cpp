// Intelligence engine: statistics, explainable anomaly detection, engineering metrics and recording analysis.
// Everything is synthetic and deterministic; recordings are read through the existing RecordingReader and never modified.

#include "../recording/recording_test_support.hpp"

#include "blackbox/analysis/analyzer.hpp"
#include "blackbox/analysis/sources.hpp"

#include <cmath>
#include <fstream>
#include <iterator>
#include <thread>

namespace blackbox::analysis {
namespace {

using robotics::Message;
constexpr std::int64_t kT0 = 1'800'000'000'000'000'000;
constexpr std::int64_t kStepNs = 100'000'000;  // 100 ms

Message stamp(Message m, std::int64_t i, std::int64_t latency_ns = 5'000'000, std::int64_t shift_ns = 0) {
    m.timestamp_ns = kT0 + i * kStepNs + shift_ns;
    m.receive_ns = m.timestamp_ns + latency_ns;
    m.sequence = static_cast<std::uint64_t>(i + 1);
    return m;
}
Message scalar(std::int64_t i, double v) { return stamp(robotics::make_scalar("s-1", "/s-1/sensor", "f", 0, v, "u"), i); }
Message imu(std::int64_t i, double ax, double ay = 0, double az = 9.81, double gx = 0) {
    return stamp(robotics::make_imu("drone-1", "/drone-1/imu", "body", 0, {ax, ay, az, gx, 0, 0}), i);
}
Message gps(std::int64_t i, double lat, double hdop, std::int64_t sats, std::int64_t fix) {
    return stamp(robotics::make_gps("drone-1", "/drone-1/gps", "wgs84", 0, {lat, 77.59, 900.0, fix, sats, hdop}), i);
}
Message cloud(std::int64_t i, std::size_t points, double range) {
    std::vector<float> xyz;
    for (std::size_t k = 0; k < points; ++k) {
        xyz.push_back(static_cast<float>(range));
        xyz.push_back(0.0f);
        xyz.push_back(static_cast<float>(0.01 * static_cast<double>(k)));
    }
    return stamp(robotics::make_point_cloud("rover-1", "/rover-1/lidar", "lidar", 0, xyz), i);
}
Message status(std::int64_t sec, const char* health, std::int64_t faults, std::int64_t restarts = 0, std::int64_t collisions = 0) {
    Message m;
    m.device_id = "rover-1";
    m.topic = "/rover-1/status";
    m.schema = "Generic";
    m.timestamp_ns = kT0 + sec * 1'000'000'000;
    m.receive_ns = m.timestamp_ns + 2'000'000;
    m.sequence = static_cast<std::uint64_t>(sec + 1);
    m.fields["health"] = std::string(health);
    m.fields["health_message"] = std::string(faults > 0 ? "sensor dropout injected" : "");
    m.fields["running"] = std::int64_t{1};
    m.fields["faults_active_count"] = faults;
    m.fields["restarts"] = restarts;
    m.fields["collisions"] = collisions;
    return m;
}
double wobble(std::int64_t i) { return 0.05 * std::sin(0.7 * static_cast<double>(i)); }  // deterministic "noise"

Report run(const std::vector<Message>& msgs, Config cfg = {}) {
    Analyzer a(cfg);
    for (const Message& m : msgs) a.feed(m);
    return a.report();
}
std::vector<const Anomaly*> of(const Report& r, const std::string& category, const std::string& sensor = {}) {
    std::vector<const Anomaly*> out;
    for (const Anomaly& a : r.anomalies)
        if (a.category == category && (sensor.empty() || a.sensor == sensor)) out.push_back(&a);
    return out;
}
const ChannelReport* channel(const Report& r, const std::string& name) {
    for (const ChannelReport& c : r.channels)
        if (c.name == name) return &c;
    return nullptr;
}

}  // namespace

// ---- statistics ------------------------------------------------------------------------------------------------------------

TEST(AnalysisStats, SummaryMatchesHandComputedValuesAndCountsInvalidReadings) {
    const double v[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, kNaN, std::numeric_limits<double>::infinity()};
    const Summary s = summarize(v);
    EXPECT_EQ(s.count, 9u);
    EXPECT_EQ(s.invalid, 2u);
    EXPECT_DOUBLE_EQ(s.mean, 5.0);
    EXPECT_DOUBLE_EQ(s.median, 5.0);
    EXPECT_NEAR(s.variance, 7.5, 1e-12);
    EXPECT_NEAR(s.stddev, std::sqrt(7.5), 1e-12);
    EXPECT_DOUBLE_EQ(s.min, 1.0);
    EXPECT_DOUBLE_EQ(s.max, 9.0);
    EXPECT_DOUBLE_EQ(s.p25, 3.0);
    EXPECT_DOUBLE_EQ(s.p75, 7.0);
    EXPECT_NEAR(s.p95, 8.6, 1e-12);
    EXPECT_TRUE(std::isnan(summarize(std::span<const double>{}).mean));
    EXPECT_TRUE(std::isnan(summarize(std::vector<double>{4.0}).stddev));  // one sample has no spread
    EXPECT_DOUBLE_EQ(median_of({3, 1, 2, 10}), 2.5);
    EXPECT_DOUBLE_EQ(mad_of({1, 2, 3, 4, 100}, 3.0), 1.0);
}

TEST(AnalysisStats, CovarianceCorrelationAndMovingAverage) {
    const std::vector<double> x{1, 2, 3, 4, 5}, y{3, 5, 7, 9, 11}, c{2, 2, 2, 2, 2};
    EXPECT_NEAR(*covariance(x, y), 5.0, 1e-12);  // y = 2x + 1: cov = 2 var(x) = 2 * 2.5
    EXPECT_NEAR(*correlation(x, y), 1.0, 1e-12);
    const std::vector<double> neg{5, 4, 3, 2, 1};
    EXPECT_NEAR(*correlation(x, neg), -1.0, 1e-12);
    EXPECT_FALSE(correlation(x, c).has_value());  // a constant has no correlation
    const std::vector<double> withnan{1, kNaN, 3, 4, 5};
    EXPECT_NEAR(*correlation(withnan, y), *correlation(std::vector<double>{1, 3, 4, 5}, std::vector<double>{3, 7, 9, 11}), 1e-12);
    EXPECT_FALSE(covariance(std::vector<double>{1}, std::vector<double>{1}).has_value());

    const auto ma = moving_average(std::vector<double>{1, 2, 3, 4, 5}, 3);
    ASSERT_EQ(ma.size(), 5u);
    EXPECT_DOUBLE_EQ(ma[0], 1.0);
    EXPECT_DOUBLE_EQ(ma[1], 1.5);
    EXPECT_DOUBLE_EQ(ma[2], 2.0);
    EXPECT_DOUBLE_EQ(ma[4], 4.0);
    const auto skip = moving_average(std::vector<double>{kNaN, 2, kNaN, 4}, 2);
    EXPECT_TRUE(std::isnan(skip[0]));
    EXPECT_DOUBLE_EQ(skip[1], 2.0);
    EXPECT_DOUBLE_EQ(skip[3], 4.0);
}

TEST(AnalysisStats, LinearFitHandlesIrregularSamplingEpochTimesAndDegenerateInput) {
    const double base = 1.8e9;  // epoch-scale seconds: a naive fit loses all precision here
    std::vector<double> t, v;
    for (const double dt : {0.0, 0.1, 0.35, 0.4, 1.0, 1.7, 2.0, 5.5}) {  // irregular spacing
        t.push_back(base + dt);
        v.push_back(3.0 + 0.5 * dt);
    }
    const auto f = linear_fit(t, v);
    ASSERT_TRUE(f.has_value());
    EXPECT_NEAR(f->slope, 0.5, 1e-6);  // limited by the spacing of doubles near 1.8e9 (~2.4e-7 s), not by the fit
    EXPECT_NEAR(f->r2, 1.0, 1e-12);
    EXPECT_FALSE(linear_fit(std::vector<double>{1, 2}, std::vector<double>{1, 2}).has_value());
    EXPECT_FALSE(linear_fit(std::vector<double>{5, 5, 5}, std::vector<double>{1, 2, 3}).has_value());
    EXPECT_TRUE(linear_fit(std::vector<double>{0, 1, 2, 3}, std::vector<double>{0, kNaN, 2, 3}).has_value());  // invalid pair skipped
}

TEST(AnalysisStats, RateStatsFindsGapsMissingAndOutOfOrderTimestamps) {
    std::vector<std::int64_t> t;
    for (int i = 0; i < 20; ++i) t.push_back(kT0 + i * kStepNs);
    t.push_back(0);                                    // missing
    t.push_back(kT0 + 5 * kStepNs);                    // out of order
    t.push_back(kT0 + 19 * kStepNs + 1'500'000'000);   // after a 1.5 s hole
    t.push_back(kT0 + 19 * kStepNs + 1'600'000'000);
    const RateStats r = rate_stats(t);
    EXPECT_EQ(r.missing, 1u);
    EXPECT_EQ(r.out_of_order, 1u);
    EXPECT_EQ(r.samples, 22u);
    EXPECT_EQ(r.gaps, 1u);
    EXPECT_NEAR(r.median_dt_ms, 100.0, 1e-9);
    EXPECT_NEAR(r.max_dt_ms, 1500.0, 1e-9);
    EXPECT_NEAR(r.gap_total_s, 1.4, 1e-9);
    EXPECT_EQ(rate_stats(std::vector<std::int64_t>{kT0}).samples, 1u);  // one sample: no rate, no crash
}

TEST(AnalysisStats, NearestTimeAlignmentCorrelatesChannelsSampledAtDifferentRates) {
    std::vector<double> ta, va, tb, vb;
    for (int i = 0; i < 100; ++i) {  // a at 10 Hz, b at 4 Hz, both linear in time
        ta.push_back(0.1 * i);
        va.push_back(0.1 * i);
    }
    for (int i = 0; i < 40; ++i) {
        tb.push_back(0.25 * i);
        vb.push_back(-2.0 * 0.25 * i);
    }
    const AlignedPairs p = align_nearest(ta, va, tb, vb, 0.13);
    EXPECT_GT(p.a.size(), 80u);
    EXPECT_LT(*correlation(p.a, p.b), -0.99);
    EXPECT_TRUE(align_nearest(ta, va, tb, vb, 0.0001).a.size() < p.a.size());  // a tight tolerance drops pairs
}

// ---- time series, drift, correlation ------------------------------------------------------------------------------------------

TEST(AnalysisSeries, TrendAndDriftAreEstimatedFromIrregularLooseSamplesAndLabelledAsEstimates) {
    std::vector<Message> msgs;
    for (int i = 0; i < 200; ++i) {
        if (i % 7 == 3) continue;  // dropouts: irregular sampling
        msgs.push_back(scalar(i, 5.0 + 0.002 * (static_cast<double>(i) * 0.1) + 0.001 * wobble(i)));
    }
    const Report r = run(msgs);
    const ChannelReport* c = channel(r, "value");
    ASSERT_NE(c, nullptr);
    ASSERT_TRUE(c->trend.has_value());
    EXPECT_NEAR(c->trend->slope, 0.002, 2e-5);
    EXPECT_GT(c->trend->r2, 0.99);
    EXPECT_NEAR(c->drift_per_hour_estimate, 7.2, 0.1);
    EXPECT_EQ(c->summary.count, msgs.size());
    EXPECT_NE(to_json(r, "live", "t").find("drift_per_hour_estimate"), std::string::npos);  // the estimate is named as one
}

TEST(AnalysisSeries, CorrelatedChannelsAreReportedWithTheirAlignedSampleCount) {
    std::vector<Message> msgs;
    for (int i = 0; i < 120; ++i) {
        const double s = std::sin(0.3 * i);
        msgs.push_back(imu(i, s, 2 * s + 0.5, 9.81 + 0.01 * std::cos(1.3 * i)));
    }
    Analyzer a;
    for (const Message& m : msgs) a.feed(m);
    const auto r = a.correlate("drone-1", "imu.ax", "drone-1", "imu.ay");
    ASSERT_TRUE(r.has_value());
    EXPECT_NEAR(r->r, 1.0, 1e-9);
    EXPECT_EQ(r->n, 120u);
    EXPECT_FALSE(a.correlate("drone-1", "imu.ax", "drone-1", "imu.nope").has_value());
    bool listed = false;
    for (const CorrelationPair& p : a.report().correlations) listed |= (p.a == "drone-1 imu.ax" && p.b == "drone-1 imu.ay");
    EXPECT_TRUE(listed);
}

// ---- anomaly detection -------------------------------------------------------------------------------------------------------

TEST(AnalysisAnomaly, ASuddenDeviationCarriesDeviceSensorTimestampSeverityValuesAndExplanation) {
    std::vector<Message> msgs;
    for (int i = 0; i < 100; ++i) msgs.push_back(scalar(i, (i == 60 ? 35.0 : 20.0) + wobble(i)));
    const Report r = run(msgs);
    const auto hits = of(r, "sudden_deviation", "value");
    ASSERT_EQ(hits.size(), 1u);
    const Anomaly& a = *hits[0];
    EXPECT_EQ(a.device, "s-1");
    EXPECT_EQ(a.topic, "/s-1/sensor");
    EXPECT_EQ(a.timestamp_ns, kT0 + 60 * kStepNs);
    EXPECT_EQ(a.severity, Severity::critical);
    EXPECT_NEAR(a.measured, 35.0 + wobble(60), 1e-9);
    EXPECT_LT(a.expected_lo, 20.0);
    EXPECT_GT(a.expected_hi, 19.9);
    EXPECT_LT(a.expected_hi, 35.0);
    EXPECT_NE(a.explanation.find("robust deviations"), std::string::npos);
    EXPECT_EQ(r.anomaly_counts.at("sudden_deviation"), 1u);
}

TEST(AnalysisAnomaly, APersistentBiasIsFoundAndAHealthyNoisySignalIsNot) {
    std::vector<Message> healthy, shifted;
    for (int i = 0; i < 300; ++i) {
        healthy.push_back(scalar(i, 20.0 + wobble(i)));
        shifted.push_back(scalar(i, 20.0 + wobble(i) + (i >= 150 ? 1.0 : 0.0)));
    }
    EXPECT_TRUE(of(run(healthy), "persistent_bias").empty());
    EXPECT_TRUE(of(run(healthy), "sudden_deviation").empty());
    const Report r = run(shifted);
    const auto hits = of(r, "persistent_bias", "value");
    ASSERT_EQ(hits.size(), 1u);
    EXPECT_NEAR(hits[0]->measured, 21.0, 0.05);
    EXPECT_NEAR((hits[0]->expected_lo + hits[0]->expected_hi) / 2.0, 20.0, 0.05);
    EXPECT_EQ(hits[0]->severity, Severity::critical);  // far above the significance floor
    EXPECT_FALSE(hits[0]->explanation.empty());
}

TEST(AnalysisAnomaly, GpsDegradationNoFixAndPositionJumpsAreSeparateExplainedEpisodes) {
    std::vector<Message> msgs;
    for (int i = 0; i < 80; ++i) {
        const bool bad = i >= 30 && i < 40;
        msgs.push_back(gps(i, 12.97 + 1e-6 * i + (i == 60 ? 0.01 : 0.0), bad ? 6.0 : 0.8, bad ? 4 : 14, i == 50 ? 0 : 3));
    }
    const Report r = run(msgs);
    const auto hdop = of(r, "gps_degradation", "gps.hdop");
    ASSERT_EQ(hdop.size(), 1u);
    EXPECT_EQ(hdop[0]->samples, 10u);  // one episode, not ten events
    EXPECT_EQ(hdop[0]->severity, Severity::critical);  // 6.0 > 2 x 2.5
    EXPECT_DOUBLE_EQ(hdop[0]->expected_hi, 2.5);
    EXPECT_EQ(of(r, "gps_degradation", "gps.satellites").size(), 1u);
    const auto fix = of(r, "gps_degradation", "gps.fix_type");
    ASSERT_EQ(fix.size(), 1u);
    EXPECT_EQ(fix[0]->severity, Severity::critical);
    EXPECT_EQ(fix[0]->timestamp_ns, kT0 + 50 * kStepNs);
    const auto jump = of(r, "gps_jump");
    ASSERT_EQ(jump.size(), 1u);  // out and straight back are consecutive samples: one episode
    EXPECT_EQ(jump[0]->samples, 2u);
    EXPECT_GT(jump[0]->measured, 1000.0);  // 0.01 degree of latitude is about 1.1 km
}

TEST(AnalysisAnomaly, StuckAndSaturatedImuReadingsAreDetected) {
    std::vector<Message> msgs;
    for (int i = 0; i < 80; ++i) {
        const bool stuck = i >= 20 && i < 60;
        msgs.push_back(imu(i, stuck ? 0.5 : 0.5 + wobble(i), wobble(i + 3), 9.81 + wobble(i + 5), i == 70 ? 40.0 : 0.01 * wobble(i)));
    }
    const Report r = run(msgs);
    const auto stuck = of(r, "imu_stuck", "imu.ax");
    ASSERT_EQ(stuck.size(), 1u);
    EXPECT_EQ(stuck[0]->samples, 11u);  // runs 30..40 of identical values
    EXPECT_DOUBLE_EQ(stuck[0]->measured, 0.5);
    EXPECT_TRUE(of(r, "imu_stuck", "imu.ay").empty());
    const auto sat = of(r, "imu_saturation", "imu.gx");
    ASSERT_EQ(sat.size(), 1u);
    EXPECT_EQ(sat[0]->severity, Severity::critical);
    EXPECT_DOUBLE_EQ(sat[0]->expected_hi, 34.9);
    EXPECT_EQ(sat[0]->timestamp_ns, kT0 + 70 * kStepNs);
}

TEST(AnalysisAnomaly, LidarDropoutAndCloseRangeEncountersAreMeasuredFromScans) {
    std::vector<Message> msgs;
    for (int i = 0; i < 60; ++i) {
        const std::size_t n = i == 30 ? 10 : i == 31 ? 1 : 100;
        const double range = (i >= 40 && i < 43) || (i >= 50 && i < 52) ? 1.0 : 5.0 + 0.01 * wobble(i);  // two close episodes
        msgs.push_back(cloud(i, n, range));
    }
    const Report r = run(msgs);
    const auto drop = of(r, "lidar_dropout", "lidar.points");
    ASSERT_EQ(drop.size(), 1u);
    EXPECT_EQ(drop[0]->samples, 2u);
    EXPECT_EQ(drop[0]->severity, Severity::warning);  // 10 and 1 returns, none empty
    EXPECT_NEAR(drop[0]->expected_lo, 50.0, 1e-9);
    const DeviceReport* dev = nullptr;
    for (const DeviceReport& d : r.devices)
        if (d.id == "rover-1") dev = &d;
    ASSERT_NE(dev, nullptr);
    EXPECT_EQ(dev->close_range_events, 2u);
    ASSERT_NE(channel(r, "lidar.min_range"), nullptr);
    EXPECT_NEAR(channel(r, "lidar.min_range")->summary.min, 1.0, 1e-6);
}

TEST(AnalysisAnomaly, LatencyMessageLossAndArrivalGapsAreReportedWithTheirThresholds) {
    std::vector<Message> msgs;
    for (int i = 0; i < 80; ++i) {
        const std::int64_t shift = i >= 50 ? 2'000'000'000 : 0;  // a 2 s outage from message 50 on (device time moves too)
        Message m = scalar(i, 1.0 + wobble(i));
        m.timestamp_ns += shift;
        m.receive_ns += shift + (i == 30 ? 600'000'000 : 0);
        if (i >= 40) m.sequence += 3;  // three messages lost before message 40
        msgs.push_back(m);
    }
    const Report r = run(msgs);
    const auto lat = of(r, "abnormal_latency");
    ASSERT_EQ(lat.size(), 1u);
    EXPECT_NEAR(lat[0]->measured, 605.0, 1e-6);
    EXPECT_DOUBLE_EQ(lat[0]->expected_hi, 250.0);
    EXPECT_EQ(lat[0]->severity, Severity::warning);
    const auto loss = of(r, "message_loss");
    ASSERT_EQ(loss.size(), 1u);
    EXPECT_DOUBLE_EQ(loss[0]->measured, 3.0);
    const auto gap = of(r, "telemetry_gap");
    ASSERT_EQ(gap.size(), 2u);  // the late message 30 (0.7 s) and the 2 s outage (2.1 s)
    EXPECT_NEAR(gap[0]->measured, 0.7, 1e-6);
    EXPECT_NEAR(gap[1]->measured, 2.1, 1e-6);
    EXPECT_EQ(gap[1]->severity, Severity::critical);  // 2.1 s > 3 x the 0.5 s threshold
    EXPECT_EQ(gap[0]->severity, Severity::warning);
    ASSERT_EQ(r.topics.size(), 1u);
    EXPECT_EQ(r.topics[0].sequence_lost, 3u);
    EXPECT_NEAR(r.topics[0].delivery_ratio, 80.0 / 83.0, 1e-12);  // measured from sequence numbers
    EXPECT_EQ(r.topics[0].arrival.gaps, 2u);
    EXPECT_EQ(r.topics[0].arrival.out_of_order, 5u);  // messages 31-35 arrived before the late message 30 did
    EXPECT_NEAR(r.topics[0].latency_ms.median, 5.0, 1e-6);
}

// ---- device health, faults, recovery -------------------------------------------------------------------------------------------

TEST(AnalysisDevice, FaultEventsRecoveryDurationAvailabilityRestartsAndHealthAreMeasuredFromStatus) {
    std::vector<Message> msgs;
    for (int s = 0; s < 60; ++s) {
        const bool fault = s >= 20 && s < 30;
        msgs.push_back(status(s, fault ? "warning" : "ok", fault ? 1 : 0, s >= 40 ? 1 : 0, s >= 50 ? 2 : 0));
    }
    const Report r = run(msgs);
    ASSERT_EQ(r.devices.size(), 1u);
    const DeviceReport& d = r.devices[0];
    ASSERT_EQ(d.faults.size(), 1u);
    EXPECT_NEAR(d.faults[0].start_s, 20.0, 1e-6);
    EXPECT_NEAR(d.faults[0].duration_s, 10.0, 1e-6);
    EXPECT_NEAR(d.recovery_mean_s, 10.0, 1e-6);
    EXPECT_NEAR(d.recovery_max_s, 10.0, 1e-6);
    EXPECT_NEAR(d.availability, 49.0 / 59.0, 1e-9);  // each 1 s interval belongs to the state that began it
    EXPECT_EQ(d.restarts, 1);
    EXPECT_EQ(d.collisions, 2);
    const auto health = of(r, "device_health");
    ASSERT_EQ(health.size(), 1u);
    EXPECT_EQ(health[0]->severity, Severity::warning);
    EXPECT_NE(health[0]->explanation.find("sensor dropout injected"), std::string::npos);
    EXPECT_EQ(of(r, "device_restart").size(), 1u);
}

TEST(AnalysisDevice, AFaultStillActiveAtTheEndIsReportedAsOpenNotAsRecovered) {
    std::vector<Message> msgs;
    for (int s = 0; s < 30; ++s) msgs.push_back(status(s, s >= 25 ? "error" : "ok", s >= 25 ? 1 : 0));
    const Report r = run(msgs);
    ASSERT_EQ(r.devices[0].faults.size(), 1u);
    EXPECT_LT(r.devices[0].faults[0].end_s, 0.0);
    EXPECT_TRUE(std::isnan(r.devices[0].recovery_mean_s));
    EXPECT_NE(to_json(r, "live", "t").find("\"duration_s\":null"), std::string::npos);
    ASSERT_EQ(of(r, "device_health").size(), 1u);
    EXPECT_EQ(of(r, "device_health")[0]->severity, Severity::critical);
}

// ---- robustness, determinism, bounds --------------------------------------------------------------------------------------------

TEST(AnalysisRobustness, InvalidReadingsMissingTimestampsAndEmptyInputNeverCrash) {
    Analyzer a;
    EXPECT_EQ(a.report().messages, 0u);
    EXPECT_FALSE(to_json(a.report(), "live", "t").empty());
    Message nan_value = scalar(1, kNaN);
    Message no_time = scalar(2, 3.0);
    no_time.timestamp_ns = 0;
    no_time.receive_ns = 0;
    Message nameless;
    nameless.schema = "Scalar";
    Message odd;
    odd.device_id = "x";
    odd.topic = "/x/y";
    odd.schema = "PointCloud";  // no fields, no blob
    for (const Message& m : {nan_value, no_time, nameless, odd}) a.feed(m);
    for (int i = 3; i < 40; ++i) a.feed(scalar(i, 1.0 + wobble(i)));
    const Report r = a.report();
    EXPECT_EQ(r.invalid_messages, 1u);  // only the nameless one is structurally invalid
    ASSERT_NE(channel(r, "value"), nullptr);
    EXPECT_GE(channel(r, "value")->summary.invalid, 1u);  // the NaN reading was counted, not averaged
    EXPECT_TRUE(std::isfinite(channel(r, "value")->summary.mean));
    std::int64_t missing = 0;
    for (const TopicReport& t : r.topics) missing += static_cast<std::int64_t>(t.missing_timestamps);
    EXPECT_GE(missing, 1);
}

TEST(AnalysisRobustness, IdenticalInputGivesByteIdenticalJsonAndReportIsRepeatable) {
    std::vector<Message> msgs;
    for (int i = 0; i < 150; ++i) {
        msgs.push_back(scalar(i, 20.0 + wobble(i) + (i == 90 ? 9.0 : 0.0) + (i >= 100 ? 0.5 : 0.0)));
        msgs.push_back(imu(i, wobble(i), 2 * wobble(i), 9.81));
        msgs.push_back(gps(i, 12.97 + 1e-6 * i, 0.8, 14, 3));
    }
    Analyzer a, b;
    for (const Message& m : msgs) {
        a.feed(m);
        b.feed(m);
    }
    const std::string ja = to_json(a.report(), "recording", "x");
    EXPECT_EQ(ja, to_json(a.report(), "recording", "x"));  // report() has no side effects
    EXPECT_EQ(ja, to_json(b.report(), "recording", "x"));
    EXPECT_GT(ja.size(), 1000u);
}

TEST(AnalysisBounds, ChannelAnomalyAndRollingLimitsHoldUnderLoad) {
    Config cfg;
    cfg.max_samples_per_channel = 100;
    cfg.max_anomalies = 5;
    std::vector<Message> msgs;
    for (int i = 0; i < 1000; ++i) msgs.push_back(scalar(i, 20.0 + wobble(i) + (i % 20 == 19 ? 50.0 : 0.0)));
    const Report capped = run(msgs, cfg);
    ASSERT_NE(channel(capped, "value"), nullptr);
    EXPECT_TRUE(channel(capped, "value")->truncated);
    EXPECT_EQ(channel(capped, "value")->summary.count, 100u);
    EXPECT_LE(capped.anomalies.size(), 5u);
    EXPECT_GT(capped.anomalies_dropped, 0u);
    EXPECT_GT(capped.anomaly_counts.at("sudden_deviation"), 5u);  // still counted
    cfg.rolling = true;
    const Report rolling = run(msgs, cfg);
    EXPECT_FALSE(channel(rolling, "value")->truncated);
    EXPECT_LE(channel(rolling, "value")->summary.count, 100u);
    EXPECT_NEAR(channel(rolling, "value")->summary.mean, 22.5, 3.0);  // the newest window, not the first
    Config few;
    few.max_topics = 2;
    Analyzer a(few);
    for (int t = 0; t < 10; ++t) {
        Message m = scalar(t, 1.0);
        m.topic = "/s-1/t" + std::to_string(t);
        a.feed(m);
    }
    EXPECT_LE(a.report().topics.size(), 2u);
    EXPECT_TRUE(a.report().channels_truncated);
}

// ---- recordings ---------------------------------------------------------------------------------------------------------------

namespace {
std::vector<std::byte> file_bytes(storage::lsm::FileSystem& fsys, const std::string& id) {
    std::shared_ptr<storage::LogStorage> st;
    EXPECT_FALSE(fsys.open(recording::file_name_for(id), false, st));
    std::uint64_t size = 0;
    EXPECT_FALSE(st->size(size));
    std::vector<std::byte> out(size);
    std::size_t got = 0;
    EXPECT_FALSE(st->read_at(0, out, got));
    out.resize(got);
    return out;
}
}  // namespace

TEST(AnalysisRecording, ASessionIsAnalysedReadOnlyAndRepeatably) {
    recording::testing::fs::MemoryFileSystem files;
    (void)recording::testing::record_session(files, "rec-a", 20);
    const std::vector<std::byte> before = file_bytes(files, "rec-a");
    auto reader = recording::testing::open_ok(files, "rec-a");
    ASSERT_NE(reader, nullptr);

    const Report r1 = analyze_recording(*reader);
    const Report r2 = analyze_recording(*reader);
    EXPECT_EQ(to_json(r1, "recording", "rec-a"), to_json(r2, "recording", "rec-a"));
    EXPECT_EQ(file_bytes(files, "rec-a"), before);  // the original recording data is untouched

    EXPECT_TRUE(r1.recording.analysed);
    EXPECT_EQ(r1.recording.state, "finalized");
    EXPECT_EQ(r1.recording.messages_expected, 60u);
    EXPECT_EQ(r1.recording.messages_read, 60u);
    EXPECT_EQ(r1.recording.read_errors, 0u);
    EXPECT_EQ(r1.recording.topics, 3u);
    EXPECT_FALSE(r1.recording.truncated);
    EXPECT_EQ(r1.messages, 60u);
    const ChannelReport* a = nullptr;
    for (const ChannelReport& c : r1.channels)
        if (c.device == "d1" && c.name == "value") a = &c;
    ASSERT_NE(a, nullptr);
    EXPECT_NEAR(a->summary.mean, 1.5 * 9.5, 1e-9);  // d1/a = 1.5 * i, i = 0..19
    ASSERT_TRUE(a->trend.has_value());
    EXPECT_NEAR(a->trend->slope, 15.0, 1e-6);  // 1.5 per 100 ms
    for (const TopicReport& t : r1.topics) EXPECT_EQ(t.count, 20u);
}

TEST(AnalysisRecording, TheLimitsStopTheReadAndSayWhy) {
    recording::testing::fs::MemoryFileSystem files;
    (void)recording::testing::record_session(files, "rec-b", 20);
    auto reader = recording::testing::open_ok(files, "rec-b");
    RecordingAnalysisOptions opt;
    opt.max_messages = 25;
    const Report r = analyze_recording(*reader, opt);
    EXPECT_TRUE(r.recording.truncated);
    EXPECT_EQ(r.recording.truncation_reason, "message limit reached");
    EXPECT_EQ(r.recording.messages_read, 25u);
}

TEST(AnalysisRecording, CancellationStopsTheReadPromptlyAndSaysSo) {
    recording::testing::fs::MemoryFileSystem files;
    (void)recording::testing::record_session(files, "rec-c", 20);
    auto reader = recording::testing::open_ok(files, "rec-c");
    std::atomic<bool> cancel{true};  // already cancelled: not a single message may be read
    RecordingAnalysisOptions opt;
    opt.cancel = &cancel;
    const Report none = analyze_recording(*reader, opt);
    EXPECT_TRUE(none.recording.truncated);
    EXPECT_EQ(none.recording.truncation_reason, "cancelled");
    EXPECT_EQ(none.recording.messages_read, 0u);
    cancel = false;  // an untouched token changes nothing
    const Report all = analyze_recording(*reader, opt);
    EXPECT_FALSE(all.recording.truncated);
    EXPECT_EQ(all.recording.messages_read, 60u);
    // cancelled from another thread while the analysis is running: it ends, reports a partial read, and never hangs
    std::thread canceller([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        cancel = true;
    });
    const Report mid = analyze_recording(*reader, opt);
    canceller.join();
    EXPECT_LE(mid.recording.messages_read, 60u);
    if (mid.recording.truncated) EXPECT_EQ(mid.recording.truncation_reason, "cancelled");
}

TEST(AnalysisRecording, ARecordingWrittenByTheM5CommitIsAnalysable) {
    std::ifstream in(std::string(CEA_RECORDING_FIXTURES) + "/m5_2585a27.cear", std::ios::binary);
    ASSERT_TRUE(in.good());
    const std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    recording::testing::fs::MemoryFileSystem files;
    std::shared_ptr<storage::LogStorage> st;
    ASSERT_FALSE(files.open("rec-20261204-100000-000.cear", true, st));
    std::vector<std::byte> bytes;
    for (const char c : raw) bytes.push_back(static_cast<std::byte>(c));
    ASSERT_FALSE(st->write_at(0, bytes));
    auto reader = recording::testing::open_ok(files, "rec-20261204-100000-000");
    ASSERT_NE(reader, nullptr);
    const Report r = analyze_recording(*reader);
    EXPECT_EQ(r.recording.messages_read, 44u);  // 20 + 2 + 20 + 2, the counts M5's own player produced
    EXPECT_EQ(r.recording.read_errors, 0u);
    EXPECT_FALSE(r.geometry.present);  // an M5 recording has no environment mesh
    ASSERT_EQ(r.topics.size(), 4u);
    EXPECT_EQ(r.devices.size(), 2u);
    ASSERT_NE(channel(r, "lidar.points"), nullptr);
    EXPECT_GT(channel(r, "lidar.points")->summary.mean, 0.0);
}

}  // namespace blackbox::analysis
