#include "blackbox/robotics/telemetry.hpp"

#include <bit>
#include <cmath>
#include <cstring>

namespace blackbox::robotics {
namespace {

using adapters::add_error;
using adapters::FieldValue;

const FieldValue* find(const adapters::Record& r, std::string_view k) {
    const auto it = r.find(k);
    return it == r.end() ? nullptr : &it->second;
}

bool number(const adapters::Record& r, std::string_view k, double& out) {
    const FieldValue* v = find(r, k);
    if (v == nullptr) return false;
    if (const auto* d = std::get_if<double>(v)) out = *d;
    else if (const auto* i = std::get_if<std::int64_t>(v)) out = static_cast<double>(*i);
    else return false;
    return std::isfinite(out);
}

void require_number(const Message& m, adapters::Issues& issues, std::string_view key, double lo, double hi) {
    double v = 0;
    const std::string path = "message." + std::string(key);
    if (!number(m.fields, key, v)) add_error(issues, "robotics.field", path, "missing or non-finite number");
    else if (v < lo || v > hi) add_error(issues, "robotics.range", path, "out of range");
}

void require_string(const Message& m, adapters::Issues& issues, std::string_view key) {
    const FieldValue* v = find(m.fields, key);
    const auto* s = v ? std::get_if<std::string>(v) : nullptr;
    if (s == nullptr || s->empty()) add_error(issues, "robotics.field", "message." + std::string(key), "missing string");
}

}  // namespace

adapters::Issues validate(const Message& m) {
    adapters::Issues issues;
    if (!valid_identifier(m.device_id)) add_error(issues, "robotics.device", "message.device_id", "invalid device id");
    if (m.topic.empty() || m.topic.size() > 256 || m.topic.front() != '/')
        add_error(issues, "robotics.topic", "message.topic", "topic must start with '/' (<=256 bytes)");
    if (m.timestamp_ns <= 0) add_error(issues, "robotics.timestamp", "message.timestamp_ns", "must be positive");
    if (m.frame_id.size() > 128) add_error(issues, "robotics.frame", "message.frame_id", "frame_id too long");
    if (m.fields.size() > 1024) add_error(issues, "robotics.size", "message.fields", "more than 1024 fields");
    for (const auto& [k, v] : m.fields)
        if (const auto* d = std::get_if<double>(&v); d != nullptr && !std::isfinite(*d))
            add_error(issues, "robotics.finite", "message." + k, "non-finite number");
    if (m.blob && m.blob->size() > kMaxBlobBytes) add_error(issues, "robotics.blob", "message.blob", "blob too large");

    constexpr double inf = 1e300;
    if (m.schema == "GpsFix") {
        require_number(m, issues, "latitude_deg", -90, 90);
        require_number(m, issues, "longitude_deg", -180, 180);
        require_number(m, issues, "altitude_m", -1e5, 1e6);
        require_number(m, issues, "fix_type", 0, 5);
        require_number(m, issues, "satellites", 0, 256);
        require_number(m, issues, "hdop", 0, inf);
    } else if (m.schema == "Imu") {
        for (const char* k : {"ax", "ay", "az", "gx", "gy", "gz"}) require_number(m, issues, k, -inf, inf);
    } else if (m.schema == "Scalar") {
        require_number(m, issues, "value", -inf, inf);
    } else if (m.schema == "CameraFrame") {
        require_string(m, issues, "uri");
        require_number(m, issues, "width", 1, 65536);
        require_number(m, issues, "height", 1, 65536);
        if (m.blob) {  // inline pixels: only rgb8 is defined, and the size must match exactly
            double w = 0, h = 0;
            const FieldValue* enc = find(m.fields, "encoding");
            const auto* es = enc ? std::get_if<std::string>(enc) : nullptr;
            if (es == nullptr || *es != "rgb8" || !number(m.fields, "width", w) || !number(m.fields, "height", h) ||
                w > 8192 || h > 8192 || m.blob->size() != static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3)
                add_error(issues, "robotics.camera", "message.blob", "inline pixels must be rgb8 with size width*height*3");
        }
    } else if (m.schema == "PointCloud") {
        if (m.frame_id.empty()) add_error(issues, "robotics.frame", "message.frame_id", "PointCloud requires a frame");
        double count = 0, stride = 0;
        const bool have = number(m.fields, "point_count", count) && number(m.fields, "point_stride", stride);
        if (!have || count < 0 || count > static_cast<double>(kMaxPointCount) || stride < 12 || stride > 256 ||
            count != std::floor(count) || stride != std::floor(stride)) {
            add_error(issues, "robotics.pointcloud", "message.fields", "bad point_count/point_stride");
        } else {
            const std::size_t expect = static_cast<std::size_t>(count) * static_cast<std::size_t>(stride);
            if (!m.blob || m.blob->size() != expect)
                add_error(issues, "robotics.pointcloud", "message.blob", "blob size != point_count * point_stride");
        }
    } else if (m.schema == "TriangleMesh") {
        double vc = 0, tc = 0;
        const bool have = number(m.fields, "vertex_count", vc) && number(m.fields, "triangle_count", tc);
        if (!have || vc < 3 || tc < 1 || vc != std::floor(vc) || tc != std::floor(tc) || tc > static_cast<double>(kMaxPublishedTriangles) * 5 || vc > tc * 3) {
            add_error(issues, "robotics.mesh", "message.fields", "bad vertex_count/triangle_count");
        } else {
            const std::size_t expect = (static_cast<std::size_t>(vc) + static_cast<std::size_t>(tc)) * 12;
            if (!m.blob || m.blob->size() != expect) {
                add_error(issues, "robotics.mesh", "message.blob", "blob size != 12 * (vertices + triangles)");
            } else {
                const auto* idx = reinterpret_cast<const std::uint8_t*>(m.blob->data()) + static_cast<std::size_t>(vc) * 12;
                for (std::size_t i = 0; i < static_cast<std::size_t>(tc) * 3; ++i) {
                    std::uint32_t v;
                    std::memcpy(&v, idx + 4 * i, 4);
                    if (static_cast<double>(v) >= vc) {
                        add_error(issues, "robotics.mesh", "message.blob", "triangle index out of range");
                        break;
                    }
                }
            }
        }
        require_string(m, issues, "content_hash");
        const FieldValue* h = find(m.fields, "content_hash");
        if (const auto* hs = h ? std::get_if<std::string>(h) : nullptr; hs != nullptr && hs->size() != 64) add_error(issues, "robotics.mesh", "message.content_hash", "must be 64 hex characters");
        if (m.frame_id != "cea-enu") add_error(issues, "robotics.frame", "message.frame_id", "TriangleMesh must be in the cea-enu frame");
    } else if (m.schema != "Generic") {
        add_error(issues, "robotics.schema", "message.schema", "unknown schema '" + m.schema + "'");
    }
    return issues;
}

namespace {
Message base(std::string device, std::string topic, std::string schema, std::string frame, std::int64_t ts) {
    Message m;
    m.device_id = std::move(device);
    m.topic = std::move(topic);
    m.schema = std::move(schema);
    m.frame_id = std::move(frame);
    m.timestamp_ns = ts;
    return m;
}
}  // namespace

Message make_gps(std::string d, std::string t, std::string f, std::int64_t ts, const GpsFix& g) {
    Message m = base(std::move(d), std::move(t), "GpsFix", std::move(f), ts);
    m.fields["latitude_deg"] = g.latitude_deg;
    m.fields["longitude_deg"] = g.longitude_deg;
    m.fields["altitude_m"] = g.altitude_m;
    m.fields["fix_type"] = g.fix_type;
    m.fields["satellites"] = g.satellites;
    m.fields["hdop"] = g.hdop;
    return m;
}

Message make_imu(std::string d, std::string t, std::string f, std::int64_t ts, const ImuSample& s) {
    Message m = base(std::move(d), std::move(t), "Imu", std::move(f), ts);
    m.fields["ax"] = s.ax; m.fields["ay"] = s.ay; m.fields["az"] = s.az;
    m.fields["gx"] = s.gx; m.fields["gy"] = s.gy; m.fields["gz"] = s.gz;
    return m;
}

Message make_scalar(std::string d, std::string t, std::string f, std::int64_t ts, double v, std::string unit) {
    Message m = base(std::move(d), std::move(t), "Scalar", std::move(f), ts);
    m.fields["value"] = v;
    m.fields["unit"] = std::move(unit);
    return m;
}

Message make_camera_ref(std::string d, std::string t, std::string f, std::int64_t ts, std::string uri, std::int64_t w,
                        std::int64_t h, std::string enc) {
    Message m = base(std::move(d), std::move(t), "CameraFrame", std::move(f), ts);
    m.fields["uri"] = std::move(uri);
    m.fields["width"] = w;
    m.fields["height"] = h;
    m.fields["encoding"] = std::move(enc);
    return m;
}

Message make_camera_rgb(std::string d, std::string t, std::string f, std::int64_t ts, std::string uri, std::int64_t w,
                        std::int64_t h, std::vector<std::byte> pixels) {
    Message m = make_camera_ref(std::move(d), std::move(t), std::move(f), ts, std::move(uri), w, h, "rgb8");
    m.blob = std::make_shared<const std::vector<std::byte>>(std::move(pixels));
    return m;
}

Message make_point_cloud(std::string d, std::string t, std::string f, std::int64_t ts, std::span<const float> xyz) {
    static_assert(std::endian::native == std::endian::little, "PointCloud blobs are little-endian float32");
    Message m = base(std::move(d), std::move(t), "PointCloud", std::move(f), ts);
    auto bytes = std::make_shared<std::vector<std::byte>>(xyz.size() * sizeof(float));
    if (!xyz.empty()) std::memcpy(bytes->data(), xyz.data(), bytes->size());
    m.fields["point_count"] = static_cast<std::int64_t>(xyz.size() / 3);
    m.fields["point_stride"] = std::int64_t{12};
    m.blob = std::move(bytes);
    return m;
}

Message make_point_cloud_xyzi(std::string d, std::string t, std::string f, std::int64_t ts, std::span<const float> xyzi) {
    static_assert(std::endian::native == std::endian::little, "PointCloud blobs are little-endian float32");
    Message m = base(std::move(d), std::move(t), "PointCloud", std::move(f), ts);
    auto bytes = std::make_shared<std::vector<std::byte>>(xyzi.size() * sizeof(float));
    if (!xyzi.empty()) std::memcpy(bytes->data(), xyzi.data(), bytes->size());
    m.fields["point_count"] = static_cast<std::int64_t>(xyzi.size() / 4);
    m.fields["point_stride"] = std::int64_t{16};
    m.fields["point_layout"] = std::string("xyzi");
    m.blob = std::move(bytes);
    return m;
}

Message make_triangle_mesh(std::string d, std::string t, std::int64_t ts, const geometry::TriangleMesh& mesh, std::string name) {
    static_assert(std::endian::native == std::endian::little, "TriangleMesh blobs are little-endian");
    Message m = base(std::move(d), std::move(t), "TriangleMesh", "cea-enu", ts);
    const std::size_t pb = mesh.positions().size() * sizeof(float), ib = mesh.indices().size() * sizeof(std::uint32_t);
    auto bytes = std::make_shared<std::vector<std::byte>>(pb + ib);
    std::memcpy(bytes->data(), mesh.positions().data(), pb);
    std::memcpy(bytes->data() + pb, mesh.indices().data(), ib);
    m.fields["vertex_count"] = static_cast<std::int64_t>(mesh.vertex_count());
    m.fields["triangle_count"] = static_cast<std::int64_t>(mesh.triangle_count());
    m.fields["content_hash"] = mesh.content_hash();
    m.fields["name"] = std::move(name);
    m.fields["unit"] = std::string("m");
    m.blob = std::move(bytes);
    return m;
}

geometry::MeshResult decode_triangle_mesh(const Message& m) {
    geometry::MeshResult r;
    if (m.schema != "TriangleMesh" || !m.blob || adapters::has_errors(validate(m))) {
        r.error = {"mesh.message", "not a valid TriangleMesh message"};
        return r;
    }
    const std::size_t vc = static_cast<std::size_t>(std::get<std::int64_t>(m.fields.at("vertex_count")));
    const std::size_t tc = static_cast<std::size_t>(std::get<std::int64_t>(m.fields.at("triangle_count")));
    std::vector<float> pos(vc * 3);
    std::vector<std::uint32_t> idx(tc * 3);
    std::memcpy(pos.data(), m.blob->data(), vc * 12);
    std::memcpy(idx.data(), m.blob->data() + vc * 12, tc * 12);
    geometry::MeshLimits lim;
    lim.max_triangles = kMaxPublishedTriangles * 5;
    r = geometry::TriangleMesh::build_indexed(pos, idx, lim);
    if (r.ok() && r.mesh->content_hash() != std::get<std::string>(m.fields.at("content_hash"))) {
        r.mesh.reset();
        r.error = {"mesh.hash_mismatch", "the message's content_hash does not match its geometry"};
    }
    return r;
}

std::span<const float> point_cloud_xyz(const Message& m) noexcept {
    const auto stride = m.fields.find("point_stride");
    if (stride != m.fields.end() && std::get_if<std::int64_t>(&stride->second) != nullptr && std::get<std::int64_t>(stride->second) != 12) return {};
    if (m.schema != "PointCloud" || !m.blob || m.blob->size() % 12 != 0) return {};
    // vector<byte> storage is allocator-aligned (>= alignof(max_align_t)), so reinterpreting as float is aligned.
    return {reinterpret_cast<const float*>(m.blob->data()), m.blob->size() / sizeof(float)};
}

adapters::Record to_record(const Message& m) {
    adapters::Record r = m.fields;
    r["device_id"] = m.device_id;
    r["topic"] = m.topic;
    r["schema"] = m.schema;
    r["frame_id"] = m.frame_id;
    r["timestamp_ns"] = m.timestamp_ns;
    r["sequence"] = static_cast<std::int64_t>(m.sequence);
    r["blob_bytes"] = static_cast<std::int64_t>(m.blob ? m.blob->size() : 0);
    return r;
}

// --- serialization ----------------------------------------------------------------------------
namespace {

constexpr std::byte kMagic0{'R'}, kMagic1{'M'};
constexpr std::uint8_t kVersion = 1;
constexpr std::size_t kMaxString = 1u << 20;
constexpr std::uint32_t kMaxEntries = 1024;

struct Writer {
    std::vector<std::byte> out;
    void u8(std::uint8_t v) { out.push_back(static_cast<std::byte>(v)); }
    void u32(std::uint32_t v) { for (int s = 24; s >= 0; s -= 8) u8(static_cast<std::uint8_t>(v >> s)); }
    void u64(std::uint64_t v) { for (int s = 56; s >= 0; s -= 8) u8(static_cast<std::uint8_t>(v >> s)); }
    void str(std::string_view s) { u32(static_cast<std::uint32_t>(s.size())); const auto* p = reinterpret_cast<const std::byte*>(s.data()); out.insert(out.end(), p, p + s.size()); }
};

struct Reader {
    std::span<const std::byte> in;
    bool ok{true};
    bool need(std::size_t n) { if (in.size() < n) ok = false; return ok; }
    std::uint8_t u8() { if (!need(1)) return 0; auto v = static_cast<std::uint8_t>(in[0]); in = in.subspan(1); return v; }
    std::uint32_t u32() { std::uint32_t v = 0; for (int i = 0; i < 4; ++i) v = (v << 8) | u8(); return v; }
    std::uint64_t u64() { std::uint64_t v = 0; for (int i = 0; i < 8; ++i) v = (v << 8) | u8(); return v; }
    std::string str() {
        const std::uint32_t n = u32();
        if (!ok || n > kMaxString || !need(n)) { ok = false; return {}; }
        std::string s(reinterpret_cast<const char*>(in.data()), n);
        in = in.subspan(n);
        return s;
    }
};

}  // namespace

std::vector<std::byte> encode(const Message& m) {
    Writer w;
    w.out.push_back(kMagic0); w.out.push_back(kMagic1); w.u8(kVersion);
    w.str(m.device_id); w.str(m.topic); w.str(m.schema); w.str(m.frame_id);
    w.u64(static_cast<std::uint64_t>(m.timestamp_ns));
    w.u64(static_cast<std::uint64_t>(m.receive_ns));
    w.u64(m.sequence);
    w.u32(static_cast<std::uint32_t>(m.fields.size()));
    for (const auto& [k, v] : m.fields) {
        w.str(k);
        w.u8(static_cast<std::uint8_t>(v.index()));
        switch (v.index()) {
            case 1: w.u64(static_cast<std::uint64_t>(std::get<std::int64_t>(v))); break;
            case 2: w.u64(std::bit_cast<std::uint64_t>(std::get<double>(v))); break;
            case 3: w.str(std::get<std::string>(v)); break;
            default: break;
        }
    }
    w.u32(static_cast<std::uint32_t>(m.metadata.size()));
    for (const auto& [k, v] : m.metadata) { w.str(k); w.str(v); }
    if (m.blob) {
        w.u8(1);
        w.u32(static_cast<std::uint32_t>(m.blob->size()));
        w.out.insert(w.out.end(), m.blob->begin(), m.blob->end());
    } else {
        w.u8(0);
    }
    return std::move(w.out);
}

std::optional<Message> decode_message(std::span<const std::byte> bytes) {
    Reader r{bytes};
    if (!r.need(3) || r.in[0] != kMagic0 || r.in[1] != kMagic1) return std::nullopt;
    r.in = r.in.subspan(2);
    if (r.u8() != kVersion) return std::nullopt;
    Message m;
    m.device_id = r.str(); m.topic = r.str(); m.schema = r.str(); m.frame_id = r.str();
    m.timestamp_ns = static_cast<std::int64_t>(r.u64());
    m.receive_ns = static_cast<std::int64_t>(r.u64());
    m.sequence = r.u64();
    const std::uint32_t nf = r.u32();
    if (!r.ok || nf > kMaxEntries) return std::nullopt;
    for (std::uint32_t i = 0; i < nf && r.ok; ++i) {
        std::string k = r.str();
        const std::uint8_t tag = r.u8();
        FieldValue v;
        switch (tag) {
            case 0: break;
            case 1: v = static_cast<std::int64_t>(r.u64()); break;
            case 2: v = std::bit_cast<double>(r.u64()); break;
            case 3: v = r.str(); break;
            default: return std::nullopt;
        }
        if (!r.ok || !m.fields.emplace(std::move(k), std::move(v)).second) return std::nullopt;
    }
    const std::uint32_t nm = r.u32();
    if (!r.ok || nm > kMaxEntries) return std::nullopt;
    for (std::uint32_t i = 0; i < nm && r.ok; ++i) {
        std::string k = r.str();
        std::string v = r.str();
        if (!r.ok || !m.metadata.emplace(std::move(k), std::move(v)).second) return std::nullopt;
    }
    const std::uint8_t has_blob = r.u8();
    if (!r.ok || has_blob > 1) return std::nullopt;
    if (has_blob == 1) {
        const std::uint32_t n = r.u32();
        if (!r.ok || n > kMaxBlobBytes || !r.need(n)) return std::nullopt;
        m.blob = std::make_shared<std::vector<std::byte>>(r.in.begin(), r.in.begin() + n);
        r.in = r.in.subspan(n);
    }
    if (!r.ok || !r.in.empty()) return std::nullopt;
    return m;
}

adapters::IngestResult TelemetryAdapter::ingest(std::string_view raw, std::string_view source) const {
    adapters::IngestResult result;
    const auto bytes = std::as_bytes(std::span(raw.data(), raw.size()));
    const std::optional<Message> m = decode_message(bytes);
    const std::string path = std::string(source);
    if (!m) {
        add_error(result.issues, "robotics.malformed", path, "not a valid robotics message");
        return result;
    }
    adapters::Issues issues = validate(*m);
    if (adapters::has_errors(issues)) {
        for (auto& i : issues) { i.path = path + ":" + i.path; result.issues.push_back(std::move(i)); }
        return result;
    }
    result.records.push_back(to_record(*m));
    return result;
}

}  // namespace blackbox::robotics
