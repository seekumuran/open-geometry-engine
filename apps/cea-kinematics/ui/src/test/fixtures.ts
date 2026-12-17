import type { Message } from '../protocol/message';
import type { DeviceInfo } from '../store/types';

export const T0 = 1_800_000_000_000_000_000n; // arbitrary fixed epoch (ns)

export function msg(partial: Partial<Message> & Pick<Message, 'topic' | 'schema'>): Message {
  return {
    deviceId: 'dev-1',
    frameId: 'f',
    timestampNs: T0,
    sequence: 1n,
    fields: {},
    metadata: { source: 'simulated' },
    blob: null,
    ...partial,
    receiveNs: partial.receiveNs ?? partial.timestampNs ?? T0, // by default a message is received when it is measured
  };
}

export const gps = (i: number, lat = 12.9716, lon = 77.5946, fix = 3): Message =>
  msg({
    topic: '/drone-1/gps',
    schema: 'GpsFix',
    deviceId: 'drone-1',
    frameId: 'wgs84',
    timestampNs: T0 + BigInt(i) * 100_000_000n,
    sequence: BigInt(i + 1),
    fields: { latitude_deg: lat, longitude_deg: lon, altitude_m: 30 + i, fix_type: fix, satellites: 14, hdop: 0.8 },
  });

export function cloud(i: number, points = 8): Message {
  const b = new Uint8Array(points * 12);
  const dv = new DataView(b.buffer);
  for (let p = 0; p < points; p++) {
    dv.setFloat32(p * 12, Math.cos(p), true);
    dv.setFloat32(p * 12 + 4, Math.sin(p), true);
    dv.setFloat32(p * 12 + 8, p * 0.1, true);
  }
  return msg({
    topic: '/rover-1/lidar',
    schema: 'PointCloud',
    deviceId: 'rover-1',
    frameId: 'rover_lidar',
    timestampNs: T0 + BigInt(i) * 100_000_000n,
    fields: { point_count: points, point_stride: 12 },
    blob: b,
  });
}

export function cloudXyzi(i: number, points = 8): Message {
  const b = new Uint8Array(points * 16);
  const dv = new DataView(b.buffer);
  for (let p = 0; p < points; p++) {
    dv.setFloat32(p * 16, Math.cos(p), true);
    dv.setFloat32(p * 16 + 4, Math.sin(p), true);
    dv.setFloat32(p * 16 + 8, p * 0.1, true);
    dv.setFloat32(p * 16 + 12, p / 10, true);
  }
  return msg({
    topic: '/rover-1/lidar',
    schema: 'PointCloud',
    deviceId: 'rover-1',
    frameId: 'rover_lidar',
    timestampNs: T0 + BigInt(i) * 100_000_000n,
    fields: { point_count: points, point_stride: 16, point_layout: 'xyzi' },
    blob: b,
  });
}

export const imu = (i: number): Message =>
  msg({
    topic: '/drone-1/imu',
    schema: 'Imu',
    deviceId: 'drone-1',
    timestampNs: T0 + BigInt(i) * 100_000_000n,
    fields: { ax: i, ay: -i, az: 9.81, gx: 0, gy: 0, gz: 0.1 },
  });

export function device(id: string, type: string, caps: { kind: string; name: string; schema: string }[], state = 'active'): DeviceInfo {
  return {
    id,
    type,
    tenant: 'studio',
    name: `simulated ${type}`,
    state,
    revision: 3,
    health: { level: 'ok', message: 'streaming', updated_ns: 0 },
    metadata: { simulated: 'true' },
    config: { rate_hz: '10' },
    capabilities: caps.map((c) => ({ ...c, topic: `/${id}/${c.name}`, frame_id: 'f', rate_hz: 10 })),
  };
}

/** A wall (4 vertices, 2 triangles at x = 10) in the TriangleMesh wire layout: float32 xyz per vertex, then uint32 indices. */
export function triangleMesh(deviceId = 'rover-1', hash = 'a'.repeat(64), name = 'wall'): Message {
  const positions = new Float32Array([10, -2, 0, 10, 2, 0, 10, 2, 3, 10, -2, 3]);
  const indices = new Uint32Array([0, 1, 2, 0, 2, 3]);
  const blob = new Uint8Array(positions.byteLength + indices.byteLength);
  blob.set(new Uint8Array(positions.buffer), 0);
  blob.set(new Uint8Array(indices.buffer), positions.byteLength);
  return msg({
    topic: `/${deviceId}/environment`,
    schema: 'TriangleMesh',
    deviceId,
    frameId: 'cea-enu',
    fields: { vertex_count: 4, triangle_count: 2, content_hash: hash, name, unit: 'm' },
    blob,
  });
}

/** The pose part of a device's /status message. */
export const poseStatus = (deviceId: string, x: number, y: number, yaw: number): Message =>
  msg({ topic: `/${deviceId}/status`, schema: 'Generic', deviceId, frameId: 'device', fields: { x_m: x, y_m: y, yaw_rad: yaw } });

/** A well-formed Intelligence report (the server's analysis::to_json shape); override pieces per test. */
export function analysisReport(over: Record<string, unknown> = {}): Record<string, unknown> {
  const stats = (mean: number | null) => ({ count: 10, invalid: 0, mean, stddev: 0.5, variance: 0.25, min: 1, p05: 1.1, p25: 1.5, median: 2, p75: 2.5, p95: 3.9, p99: 4, max: 4 });
  return {
    version: 1,
    mode: 'recording',
    source: 'rec-a',
    basis: 'Fields ending in _estimate are derived estimates; all other metrics are measured.',
    messages: 120,
    invalid_messages: 0,
    first_receive_ns: 1800000000000000000,
    last_receive_ns: 1800000010000000000,
    truncated: false,
    channels: [{ device: 'drone-1', topic: '/drone-1/imu', name: 'imu.ax', duration_s: 10, truncated: false, summary: stats(2.5), trend_slope_per_s: 0.01, trend_r2: 0.4, drift_per_hour_estimate: 36, spark: [1, 2, null, 3, 4] }],
    topics: [{ topic: '/drone-1/imu', device: 'drone-1', schema: 'Imu', count: 100, mean_hz: 10, median_dt_ms: 100, p95_dt_ms: 101, max_dt_ms: 120, jitter_ms: 2, gaps: 0, gap_total_s: 0, out_of_order: 0, missing_timestamps: 0, latency_ms: stats(5), sequence_lost: 2, sequence_reordered: 0, delivery_ratio: 0.98, delivery_ratio_estimate: 1 }],
    devices: [{ id: 'rover-1', status_messages: 10, observed_s: 10, uptime_s: 9, availability: 0.9, fault_count: 1, faults: [{ start_s: 2, end_s: 4, duration_s: 2 }], recovery_mean_s: 2, recovery_max_s: 2, restarts: 0, collisions: 3, close_range_events: 2, max_delay_queue: 0, delay_overflow: 0, sensor_stability_estimate: 0.97 }],
    anomalies: [
      { device: 'drone-1', topic: '/drone-1/imu', sensor: 'imu.ax', timestamp_ns: 1800000003000000000, category: 'sudden_deviation', severity: 'critical', measured: 35, expected_lo: 19, expected_hi: 21, samples: 1, explanation: 'imu.ax = 35 is 40 robust deviations from the recent median 20' },
      { device: 'rover-1', topic: '/rover-1/status', sensor: 'status', timestamp_ns: 1800000004000000000, category: 'device_health', severity: 'warning', measured: 1, expected_lo: null, expected_hi: 0, samples: 3, explanation: "health is 'warning'" },
    ],
    anomaly_counts: { sudden_deviation: 1, device_health: 1 },
    anomalies_dropped: 0,
    correlations: [{ a: 'drone-1 imu.ax', b: 'drone-1 imu.ay', r: 0.99, n: 100 }],
    geometry: { present: true, name: 'wall', hash: 'abc', unit: 'm', triangles: 12, messages: 2 },
    recording: { analysed: true, state: 'finalized', messages_expected: 120, messages_read: 120, read_errors: 0, dropped_by_recorder: 0, recorder_gaps: 0, duration_s: 10, file_bytes: 4096, topics: 3, truncated: false, truncation_reason: '' },
    ...over,
  };
}

export const FLEET: DeviceInfo[] = [
  device('rover-1', 'rover', [{ kind: 'lidar', name: 'lidar', schema: 'PointCloud' }]),
  device('drone-1', 'quadcopter', [
    { kind: 'gps', name: 'gps', schema: 'GpsFix' },
    { kind: 'imu', name: 'imu', schema: 'Imu' },
  ]),
];
