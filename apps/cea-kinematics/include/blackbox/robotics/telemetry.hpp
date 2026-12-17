#pragma once

// bb-robotics / telemetry: the robotics message model.
//
// adapters::Record is a flat bag of scalars (int64/double/string): it cannot carry arrays or
// binary data, and has no device/topic/frame/timestamp identity. Rather than widen Record
// (which would touch every existing consumer), a Message *wraps* it: structured scalar fields
// stay a Record (so they flow into the existing pipeline unchanged via to_record()), and bulk
// data (point clouds) rides as an immutable shared byte blob, copied by pointer, never by value.
//
// Timestamps: `timestamp_ns` is the device's measurement time (Unix ns) and is never modified
// by the platform; `receive_ns` is host arrival time; `sequence` is assigned per topic by the bus.

#include "blackbox/adapters/source.hpp"
#include "blackbox/geometry/mesh.hpp"
#include "blackbox/robotics/device.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace blackbox::robotics {

using Blob = std::shared_ptr<const std::vector<std::byte>>;

inline constexpr std::size_t kMaxBlobBytes = 64u << 20;  ///< Hard cap on one message's blob.
inline constexpr std::size_t kMaxPointCount = 4'000'000;

struct Message {
    std::string device_id;
    std::string topic;
    std::string schema;    ///< "PointCloud", "GpsFix", "Imu", "CameraFrame", "Scalar", "Generic"
    std::string frame_id;  ///< Coordinate frame the data is expressed in.
    std::int64_t timestamp_ns{0};
    std::int64_t receive_ns{0};
    std::uint64_t sequence{0};
    adapters::Record fields;
    Blob blob;             ///< Optional bulk payload.
    std::map<std::string, std::string> metadata;
};

/// Structural + schema-specific validation. Empty result = valid.
[[nodiscard]] adapters::Issues validate(const Message& message);

// --- Constructors for the supported schemas -------------------------------------------------
struct GpsFix {
    double latitude_deg{0}, longitude_deg{0}, altitude_m{0};
    std::int64_t fix_type{0};  ///< 0 none, 1 GPS, 2 DGPS, 3 RTK float, 4 RTK fixed
    std::int64_t satellites{0};
    double hdop{0};
};
struct ImuSample {
    double ax{0}, ay{0}, az{0};  ///< m/s^2
    double gx{0}, gy{0}, gz{0};  ///< rad/s
};

[[nodiscard]] Message make_gps(std::string device, std::string topic, std::string frame, std::int64_t ts_ns, const GpsFix& fix);
[[nodiscard]] Message make_imu(std::string device, std::string topic, std::string frame, std::int64_t ts_ns, const ImuSample& s);
[[nodiscard]] Message make_scalar(std::string device, std::string topic, std::string frame, std::int64_t ts_ns, double value,
                                  std::string unit);
/// A camera frame *reference* (URI + geometry); pixels are not carried.
[[nodiscard]] Message make_camera_ref(std::string device, std::string topic, std::string frame, std::int64_t ts_ns,
                                      std::string uri, std::int64_t width, std::int64_t height, std::string encoding);
/// A synthetic/real RGB8 camera frame carried inline (width*height*3 bytes, row-major).
[[nodiscard]] Message make_camera_rgb(std::string device, std::string topic, std::string frame, std::int64_t ts_ns,
                                      std::string uri, std::int64_t width, std::int64_t height,
                                      std::vector<std::byte> pixels);
/// Packs xyz float triples (3 floats per point, little-endian IEEE-754 as stored by the host)
/// into a PointCloud blob (stride 12). `xyz.size()` must be a multiple of 3.
[[nodiscard]] Message make_point_cloud(std::string device, std::string topic, std::string frame, std::int64_t ts_ns,
                                       std::span<const float> xyz);

/// Packs x, y, z, intensity quadruples (4 floats per point, stride 16) into a PointCloud blob.
/// `xyzi.size()` must be a multiple of 4.
[[nodiscard]] Message make_point_cloud_xyzi(std::string device, std::string topic, std::string frame, std::int64_t ts_ns,
                                            std::span<const float> xyzi);

/// A static environment mesh (schema "TriangleMesh"): fields vertex_count, triangle_count, content_hash (the mesh's SHA-256, see
/// TriangleMesh::content_hash), name, unit ("m"); frame_id "cea-enu"; blob = float32 xyz per vertex, then uint32 triangle indices
/// (little-endian). Meshes above kMaxPublishedTriangles are never published (they still serve sensing); see VIRTUAL_DEVICES.md.
inline constexpr std::size_t kMaxPublishedTriangles = 200'000;
[[nodiscard]] Message make_triangle_mesh(std::string device, std::string topic, std::int64_t ts_ns, const geometry::TriangleMesh& mesh, std::string name);
/// Rebuilds the mesh from a TriangleMesh message (revalidates it, and checks the hash the message claims).
[[nodiscard]] geometry::MeshResult decode_triangle_mesh(const Message& message);

/// Zero-copy view of a stride-12 PointCloud blob as floats (nullptr data if not a valid xyz cloud).
[[nodiscard]] std::span<const float> point_cloud_xyz(const Message& message) noexcept;

// --- Integration with existing ingestion ------------------------------------------------------
/// Flattens a message into the existing generic Record (structured fields + identity columns +
/// "blob_bytes"); the blob itself is not copied into the Record.
[[nodiscard]] adapters::Record to_record(const Message& message);

// --- Binary serialization (wire/gateway payload) ------------------------------------------------
[[nodiscard]] std::vector<std::byte> encode(const Message& message);
/// Rejects truncation, trailing bytes, oversize lengths and unknown tags (nullopt).
[[nodiscard]] std::optional<Message> decode_message(std::span<const std::byte> bytes);

/// adapters::Adapter over encoded messages: `raw` is one encode()d Message. Invalid messages
/// become Issues (code robotics.*), not records.
class TelemetryAdapter final : public adapters::Adapter {
public:
    [[nodiscard]] std::string_view name() const override { return "robotics.message"; }
    [[nodiscard]] adapters::IngestResult ingest(std::string_view raw, std::string_view source) const override;
};

}  // namespace blackbox::robotics
