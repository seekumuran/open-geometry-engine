#include "robotics_test_support.hpp"

#include <cstring>

namespace blackbox::robotics {
using namespace testing;

TEST(RoboticsTelemetry, GpsValidation) {
    auto ok = make_gps("d", "/d/gps", "wgs84", kNowNs, {12.9, 77.5, 30, 3, 12, 0.9});
    EXPECT_FALSE(adapters::has_errors(validate(ok)));
    auto bad_lat = make_gps("d", "/d/gps", "wgs84", kNowNs, {91.0, 77.5, 30, 3, 12, 0.9});
    EXPECT_TRUE(adapters::has_errors(validate(bad_lat)));
    auto bad_lon = make_gps("d", "/d/gps", "wgs84", kNowNs, {10, 181.0, 30, 3, 12, 0.9});
    EXPECT_TRUE(adapters::has_errors(validate(bad_lon)));
    auto nan = make_gps("d", "/d/gps", "wgs84", kNowNs, {std::nan(""), 0, 0, 1, 1, 1});
    EXPECT_TRUE(adapters::has_errors(validate(nan)));
    auto missing = ok;
    missing.fields.erase("hdop");
    EXPECT_TRUE(adapters::has_errors(validate(missing)));
    auto no_ts = make_gps("d", "/d/gps", "wgs84", 0, {1, 1, 1, 1, 1, 1});
    EXPECT_TRUE(adapters::has_errors(validate(no_ts)));
}

TEST(RoboticsTelemetry, ImuScalarAndCameraSchemas) {
    EXPECT_FALSE(adapters::has_errors(validate(make_imu("d", "/d/imu", "body", kNowNs, {0, 0, 9.8, 0, 0, 0.1}))));
    EXPECT_TRUE(adapters::has_errors(validate(make_imu("d", "/d/imu", "body", kNowNs, {HUGE_VAL, 0, 0, 0, 0, 0}))));
    EXPECT_FALSE(adapters::has_errors(validate(make_scalar("d", "/d/s", "f", kNowNs, 1.5, "C"))));
    EXPECT_FALSE(adapters::has_errors(validate(make_camera_ref("d", "/d/cam", "cam", kNowNs, "file:///x.jpg", 640, 480, "jpeg"))));
    EXPECT_TRUE(adapters::has_errors(validate(make_camera_ref("d", "/d/cam", "cam", kNowNs, "", 640, 480, "jpeg"))));
    EXPECT_TRUE(adapters::has_errors(validate(make_camera_ref("d", "/d/cam", "cam", kNowNs, "u", 0, 480, "jpeg"))));
    auto px = [](std::size_t n) { return std::vector<std::byte>(n, std::byte{7}); };
    EXPECT_FALSE(adapters::has_errors(validate(make_camera_rgb("d", "/d/cam", "cam", kNowNs, "sim://d", 4, 2, px(24)))));
    EXPECT_TRUE(adapters::has_errors(validate(make_camera_rgb("d", "/d/cam", "cam", kNowNs, "sim://d", 4, 2, px(23)))));
    Message wrong_enc = make_camera_rgb("d", "/d/cam", "cam", kNowNs, "sim://d", 4, 2, px(24));
    wrong_enc.fields["encoding"] = std::string("bgr16");
    EXPECT_TRUE(adapters::has_errors(validate(wrong_enc)));
    Message unknown = make_scalar("d", "/d/s", "f", kNowNs, 1, "");
    unknown.schema = "Nope";
    EXPECT_TRUE(adapters::has_errors(validate(unknown)));
}

TEST(RoboticsTelemetry, PointCloudBinaryPayloadIsSharedNotCopied) {
    const std::vector<float> xyz{1, 2, 3, 4, 5, 6};
    Message m = make_point_cloud("d", "/d/lidar", "lidar", kNowNs, xyz);
    EXPECT_FALSE(adapters::has_errors(validate(m)));
    const auto view = point_cloud_xyz(m);
    ASSERT_EQ(view.size(), 6u);
    EXPECT_FLOAT_EQ(view[4], 5.0f);
    Message copy = m;  // copying a Message shares the blob
    EXPECT_EQ(copy.blob.get(), m.blob.get());
    EXPECT_EQ(std::get<std::int64_t>(m.fields["point_count"]), 2);
}

TEST(RoboticsTelemetry, PointCloudRejectsInconsistentOrOversized) {
    Message m = make_point_cloud("d", "/d/lidar", "lidar", kNowNs, std::vector<float>{1, 2, 3});
    Message wrong_count = m;
    wrong_count.fields["point_count"] = std::int64_t{2};
    EXPECT_TRUE(adapters::has_errors(validate(wrong_count)));
    Message no_blob = m;
    no_blob.blob.reset();
    EXPECT_TRUE(adapters::has_errors(validate(no_blob)));
    Message no_frame = m;
    no_frame.frame_id.clear();
    EXPECT_TRUE(adapters::has_errors(validate(no_frame)));
    Message huge = m;
    huge.fields["point_count"] = static_cast<std::int64_t>(kMaxPointCount + 1);
    EXPECT_TRUE(adapters::has_errors(validate(huge)));
    Message bad_stride = m;
    bad_stride.fields["point_stride"] = std::int64_t{4};
    EXPECT_TRUE(adapters::has_errors(validate(bad_stride)));
}

TEST(RoboticsTelemetry, SerializationRoundTripPreservesEverything) {
    Message m = make_point_cloud("rover-1", "/rover-1/lidar", "lidar", kNowNs + 123, std::vector<float>{1, 2, 3});
    m.receive_ns = kNowNs + 999;
    m.sequence = 42;
    m.metadata["k"] = "v";
    m.fields["note"] = std::string("hi");
    const auto bytes = encode(m);
    const auto back = decode_message(bytes);
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(back->timestamp_ns, kNowNs + 123);  // timestamp preserved bit-exact
    EXPECT_EQ(back->receive_ns, kNowNs + 999);
    EXPECT_EQ(back->sequence, 42u);
    EXPECT_EQ(back->fields, m.fields);
    EXPECT_EQ(back->metadata, m.metadata);
    ASSERT_TRUE(back->blob);
    EXPECT_EQ(*back->blob, *m.blob);
    const auto g = make_gps("d", "/d/gps", "wgs84", kNowNs, {12.34567890123, 77.1, 1, 1, 1, 1});
    EXPECT_EQ(std::get<double>(decode_message(encode(g))->fields["latitude_deg"]), 12.34567890123);
}

TEST(RoboticsTelemetry, MalformedPayloadsAreRejectedNeverCrash) {
    const auto good = encode(make_gps("d", "/d/gps", "wgs84", kNowNs, {1, 1, 1, 1, 1, 1}));
    for (std::size_t n = 0; n < good.size(); ++n)  // every truncation
        EXPECT_FALSE(decode_message(std::span(good.data(), n)).has_value()) << n;
    auto trailing = good;
    trailing.push_back(std::byte{0});
    EXPECT_FALSE(decode_message(trailing).has_value());
    auto bad_magic = good;
    bad_magic[0] = std::byte{'X'};
    EXPECT_FALSE(decode_message(bad_magic).has_value());
    // every single-byte corruption must either decode or be rejected, never fault (ASan/UBSan)
    for (std::size_t i = 0; i < good.size(); ++i) {
        auto c = good;
        c[i] ^= std::byte{0xFF};
        (void)decode_message(c);
    }
    // oversized blob length claim
    auto pc = encode(make_point_cloud("d", "/d/l", "f", kNowNs, std::vector<float>{1, 2, 3}));
    pc[pc.size() - 12 - 4] = std::byte{0x7F};  // blob length high byte
    EXPECT_FALSE(decode_message(pc).has_value());
}

TEST(RoboticsTelemetry, FlowsThroughExistingAdapterRecordPipeline) {
    const TelemetryAdapter adapter;
    adapters::Adapter& generic = const_cast<TelemetryAdapter&>(adapter);  // via the generic interface
    const auto raw = encode(make_gps("d", "/d/gps", "wgs84", kNowNs, {12.9, 77.5, 30, 3, 12, 0.9}));
    const auto r = generic.ingest(std::string_view(reinterpret_cast<const char*>(raw.data()), raw.size()), "msg-1");
    ASSERT_TRUE(r.ok());
    ASSERT_EQ(r.records.size(), 1u);
    EXPECT_EQ(std::get<std::string>(r.records[0].at("device_id")), "d");
    EXPECT_EQ(std::get<double>(r.records[0].at("latitude_deg")), 12.9);
    EXPECT_EQ(std::get<std::int64_t>(r.records[0].at("timestamp_ns")), kNowNs);

    const auto bad = encode(make_gps("d", "/d/gps", "wgs84", kNowNs, {99, 0, 0, 1, 1, 1}));
    const auto rb = generic.ingest(std::string_view(reinterpret_cast<const char*>(bad.data()), bad.size()), "msg-2");
    EXPECT_FALSE(rb.ok());
    EXPECT_TRUE(rb.records.empty());
    EXPECT_NE(rb.issues[0].path.find("msg-2"), std::string::npos);
    EXPECT_FALSE(generic.ingest("garbage", "msg-3").ok());
}

TEST(RoboticsTelemetry, PointCloudWithIntensityUsesStride16) {
    const std::vector<float> xyzi{1, 2, 3, 0.5f, 4, 5, 6, 0.9f};
    Message m = make_point_cloud_xyzi("d", "/d/lidar", "lidar", kNowNs, xyzi);
    EXPECT_FALSE(adapters::has_errors(validate(m)));
    EXPECT_EQ(std::get<std::int64_t>(m.fields.at("point_count")), 2);
    EXPECT_EQ(std::get<std::int64_t>(m.fields.at("point_stride")), 16);
    EXPECT_EQ(m.blob->size(), 32u);
    EXPECT_TRUE(point_cloud_xyz(m).empty());  // the xyz-only view refuses a stride-16 cloud rather than misreading it
    Message wrong = m;
    wrong.fields["point_count"] = std::int64_t{3};
    EXPECT_TRUE(adapters::has_errors(validate(wrong)));
    const auto back = decode_message(encode(m));
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(*back->blob, *m.blob);
}

}  // namespace blackbox::robotics
