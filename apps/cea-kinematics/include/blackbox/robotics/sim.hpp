#pragma once

// bb-robotics / sim: the virtual devices. A SimulatedDevice is a DeviceAdapter (the same interface a physical
// adapter would implement) assembled from separately testable parts:
//
//   Environment  (environment.hpp)  geometry + moving objects, queried, never mutated by devices
//   Vehicle      (vehicle.hpp)      device state: pose, velocity, acceleration, mode
//   SensorModel  (sensors.hpp)      configurable measurement models reading environment + vehicle
//   Faults       (faults.hpp)       deterministic fault windows applied between sensor and bus
//   SimulatedDevice (this file)     schedules sensors, applies faults, owns lifecycle/health/commands
//
// Software validation only: the data models *our assumptions* about a rover LiDAR and a drone GPS/IMU, not a
// physical device, its protocol or its timing. Nothing here has been run against hardware.
//
//   rover      : sensor "lidar" (PointCloud xyzi, frame "rover_lidar"). Drives in the environment (`drive`).
//   quadcopter : sensors "gps" (GpsFix, frame "wgs84") and "imu" (Imu, frame "drone_body"); flight modes
//                landed/takeoff/orbit/hover/landing (`takeoff`, `land`, `hover`, `resume`).
//   generic    : one "sensor" capability (Scalar) emitting a seeded sine wave.
//   Optional "status" capability (Generic, 1 Hz and on every change): device state, active faults, per-sensor
//   counters, vehicle pose and the sensor configuration - the channel through which faults reach recordings.
//
// Same seed + same poll timestamps + same commands => byte-identical output.
// Every message carries metadata source=simulated, virtual=true.
//
// Commands: stop, start, drop_link, restart, gps_dropout (seconds 1..300, alias of a gps_loss fault),
//   inject_fault (kind, seconds, [target], [param], [start_in]), clear_fault (id | all),
//   drive (speed, yaw_rate; rover), takeoff | land | hover | resume (quadcopter).
// Configuration: see docs/VIRTUAL_DEVICES.md; unknown, out-of-range, incompatible and (at runtime) creation-only
// keys are rejected as Issues and nothing is applied.

#include "blackbox/robotics/environment.hpp"
#include "blackbox/robotics/faults.hpp"
#include "blackbox/robotics/hal.hpp"
#include "blackbox/robotics/registry.hpp"
#include "blackbox/robotics/sensors.hpp"
#include "blackbox/robotics/vehicle.hpp"

#include <deque>
#include <map>
#include <memory>
#include <mutex>

namespace blackbox::robotics {

struct SimOptions {
    std::string id;
    std::string tenant;
    DeviceType type{DeviceType::rover};
    std::uint64_t seed{1};
    std::size_t lidar_points{480};   ///< azimuth steps per ring over 360 degrees
    std::size_t lidar_rings{32};
    double lidar_height_m{1.8};      ///< sensor height above the ground plane
    double base_lat_deg{12.9716}, base_lon_deg{77.5946};  ///< Arbitrary fixed origin.
    double circle_radius_m{25.0};
    double circle_period_s{60.0};
    std::string environment{"street"};  ///< Environment::preset name
    std::string environment_objects;    ///< extra objects, Environment::add_from_spec syntax
    bool status_topic{false};           ///< add the "status" capability
    bool start_flying{true};            ///< quadcopter only
    DroneParams::Trajectory trajectory{DroneParams::Trajectory::circle};
    double altitude_m{30.0};
    double rover_start_x{0}, rover_start_y{0}, rover_start_yaw{0};
    /// An imported triangle mesh added to the environment (already metres / ENU, see geometry::GeometryLibrary).
    std::shared_ptr<const geometry::TriangleMesh> environment_mesh;
    std::string mesh_name;                 ///< name it was loaded under (metadata / status)
    Vec3 mesh_offset;                      ///< translation applied to the mesh
    float mesh_reflectivity{0.5f};
};

class SimulatedDevice final : public DeviceAdapter {
public:
    explicit SimulatedDevice(SimOptions options);

    // DeviceLink
    [[nodiscard]] std::error_code connect() override;
    void disconnect() override;
    [[nodiscard]] bool connected() const override;
    // TelemetrySource / CommandExecutor / Configurable / DeviceAdapter
    [[nodiscard]] std::error_code poll(std::int64_t now_ns, std::vector<Message>& out) override;
    [[nodiscard]] CommandResult execute(const Command& command) override;
    [[nodiscard]] adapters::Issues apply_config(const std::map<std::string, std::string>& config) override;
    [[nodiscard]] DeviceDefinition describe() const override;
    [[nodiscard]] std::string id() const override { return opt_.id; }
    [[nodiscard]] Health health(std::int64_t now_ns) const override;

    void set_fail_connect(bool fail);
    /// Absolute GPS-loss window on the poll clock (kept for the original test API).
    void set_gps_dropout(std::int64_t from_ns, std::int64_t to_ns);
    /// Schedules a fault on the poll clock. Issues for unknown targets, incompatible kinds, or a full schedule.
    [[nodiscard]] adapters::Issues schedule_fault(FaultSpec fault);
    /// Adds a sensor before the device is attached (extensibility hook). Capability names must be unique.
    [[nodiscard]] adapters::Issues add_sensor(std::unique_ptr<SensorModel> sensor);

    struct SensorCounters {
        std::uint64_t emitted{0}, suppressed{0}, lost{0}, delayed{0};
    };
    struct Stats {
        std::map<std::string, SensorCounters> sensors;
        std::uint64_t restarts{0}, reconnects{0}, delay_overflow{0};
        std::size_t delay_queue{0};
        std::uint64_t geometry_published{0};
        std::vector<FaultSpec> faults;  ///< scheduled or active (expired ones are pruned)
        double sim_time_s{0};
        VehicleState vehicle;
    };
    [[nodiscard]] Stats stats() const;
    [[nodiscard]] const Environment& environment() const noexcept { return env_; }

    static constexpr std::size_t kMaxDelayQueue = 256;
    /// The environment mesh is republished on this period of the poll clock (and at the first poll after start, reconnect or restart):
    /// the bus does not latch, so a late subscriber or a seeking player gets it within this bound. 0.1 Hz.
    static constexpr std::int64_t kGeometryPeriodNs = 10'000'000'000;

private:
    struct Slot {
        std::unique_ptr<SensorModel> sensor;
        std::int64_t next_due_ns{0};
        SensorCounters counters;
    };
    struct Effect {
        bool silent{false}, no_fix{false}, invalid{false};
        double delay_s{0}, loss{0};
        const char* why{nullptr};
        HealthLevel severity{HealthLevel::ok};
    };
    struct Pending {
        FaultSpec fault;
    };

    [[nodiscard]] Effect effect_on(const SensorModel& sensor, std::int64_t now_ns) const;
    [[nodiscard]] adapters::Issues apply_config_locked(const std::map<std::string, std::string>& config);
    [[nodiscard]] adapters::Issues check_fault_target(const FaultSpec& f) const;
    [[nodiscard]] Message make_status(std::int64_t now_ns) const;
    [[nodiscard]] std::string status_signature(std::int64_t now_ns) const;
    [[nodiscard]] const VehicleState& vehicle_state() const;
    void reset_locked();
    [[nodiscard]] Slot* slot(std::string_view name);
    [[nodiscard]] bool has_kind(SensorKind k) const;
    [[nodiscard]] Health health_locked(std::int64_t now_ns) const;
    [[nodiscard]] bool publishes_geometry() const noexcept { return opt_.environment_mesh && opt_.environment_mesh->triangle_count() <= kMaxPublishedTriangles; }
    [[nodiscard]] std::map<std::string, std::string> config_locked() const;

    SimOptions opt_;
    mutable std::mutex mu_;
    Environment env_;
    RoverVehicle rover_;
    DroneVehicle drone_;
    std::vector<Slot> slots_;
    std::vector<FaultSpec> faults_;
    std::vector<Pending> pending_;
    std::multimap<std::int64_t, Message> delayed_;
    std::map<std::string, std::int64_t> last_release_;  ///< per topic: release time of the newest held message (keeps order)
    std::uint32_t next_fault_id_{1};
    bool connected_{false}, fail_connect_{false}, running_{true};
    double time_scale_{1.0}, elapsed_s_{0};
    std::int64_t last_poll_ns_{-1}, last_status_ns_{0}, last_geometry_ns_{0};
    std::uint64_t geometry_published_{0};
    std::string last_signature_;
    std::uint64_t restarts_{0}, reconnects_{0}, delay_overflow_{0};
    bool ever_connected_{false};
};

// --- creation, validation, discovery -----------------------------------------------------------------
/// Result of resolving a geometry name (the caller authorizes, audits and confines the lookup; the factory only consumes it).
struct ResolvedGeometry {
    std::shared_ptr<const geometry::TriangleMesh> mesh;   ///< null on error
    std::string name, error_code, error;
};
using GeometryResolver = std::function<ResolvedGeometry(const std::string& name)>;

struct VirtualDeviceSpec {
    std::string id;
    std::string tenant;
    DeviceType type{DeviceType::rover};
    /// Creation-only keys (seed, environment, environment.objects, status_topic, flight.*, rover.start_*) plus any
    /// runtime key (see docs/VIRTUAL_DEVICES.md). Unknown or incompatible keys are rejected.
    std::map<std::string, std::string> config;
    /// Needed only for `environment.mesh`. Without it that key is refused ("geometry import is not available").
    GeometryResolver geometry{};
};

struct CreateResult {
    std::shared_ptr<SimulatedDevice> device;  ///< null when `issues` has errors
    adapters::Issues issues;
    [[nodiscard]] bool ok() const noexcept { return device != nullptr && !adapters::has_errors(issues); }
};

/// The one validated path for making a virtual device (used by the Studio's create command, the catalog and tests).
[[nodiscard]] CreateResult create_virtual_device(const VirtualDeviceSpec& spec);

/// Discovery inside the virtual environment: lists the virtual devices that *could* be instantiated and builds them.
/// Discovered definitions are not attached; hand them to DeviceRegistry::register_discovered or instantiate().
class VirtualDeviceCatalog final : public DeviceDiscovery {
public:
    static constexpr std::size_t kMaxEntries = 256;
    [[nodiscard]] adapters::Issues add(VirtualDeviceSpec spec);
    [[nodiscard]] std::vector<DeviceDefinition> discover() override;
    [[nodiscard]] CreateResult instantiate(std::string_view id) const;
    [[nodiscard]] std::size_t size() const noexcept { return specs_.size(); }

private:
    std::map<std::string, VirtualDeviceSpec, std::less<>> specs_;
};

}  // namespace blackbox::robotics
