// The Intelligence report as the server sends it (C++ analysis::to_json), a strict parser, and the comparison of two reports.
// Numbers the server could not compute arrive as null. Metrics whose name ends in `_estimate` are derived estimates; the rest are
// measured on the analysed messages. Simulated telemetry says nothing about real-world accuracy, and the UI says so.

export type Severity = 'info' | 'warning' | 'critical';
const SEVERITIES = new Set<string>(['info', 'warning', 'critical']);
export type Num = number | null;

export interface Stats {
  count: number;
  invalid: number;
  mean: Num;
  stddev: Num;
  variance: Num;
  min: Num;
  p05: Num;
  p25: Num;
  median: Num;
  p75: Num;
  p95: Num;
  p99: Num;
  max: Num;
}
export interface AnalysisChannel {
  device: string;
  topic: string;
  name: string;
  duration_s: number;
  truncated: boolean;
  summary: Stats;
  trend_slope_per_s: Num;
  trend_r2: Num;
  drift_per_hour_estimate: Num;
  spark: Num[];
}
export interface AnalysisTopic {
  topic: string;
  device: string;
  schema: string;
  count: number;
  mean_hz: Num;
  median_dt_ms: Num;
  p95_dt_ms: Num;
  max_dt_ms: Num;
  jitter_ms: Num;
  gaps: number;
  gap_total_s: Num;
  out_of_order: number;
  missing_timestamps: number;
  latency_ms: Stats;
  sequence_lost: number;
  sequence_reordered: number;
  delivery_ratio: Num;
  delivery_ratio_estimate: Num;
}
export interface AnalysisDevice {
  id: string;
  status_messages: number;
  observed_s: Num;
  uptime_s: Num;
  availability: Num;
  fault_count: number;
  faults: { start_s: Num; end_s: Num; duration_s: Num }[];
  recovery_mean_s: Num;
  recovery_max_s: Num;
  restarts: number;
  collisions: number;
  close_range_events: number;
  max_delay_queue: Num;
  delay_overflow: Num;
  sensor_stability_estimate: Num;
}
export interface AnalysisAnomaly {
  device: string;
  topic: string;
  sensor: string;
  timestamp_ns: number;
  category: string;
  severity: Severity;
  measured: Num;
  expected_lo: Num;
  expected_hi: Num;
  samples: number;
  explanation: string;
}
export interface AnalysisReport {
  version: 1;
  mode: 'live' | 'recording';
  source: string;
  basis: string;
  messages: number;
  invalid_messages: number;
  first_receive_ns: number;
  last_receive_ns: number;
  truncated: boolean;
  channels: AnalysisChannel[];
  topics: AnalysisTopic[];
  devices: AnalysisDevice[];
  anomalies: AnalysisAnomaly[];
  anomaly_counts: Record<string, number>;
  anomalies_dropped: number;
  correlations: { a: string; b: string; r: Num; n: number }[];
  geometry: { present: boolean; name: string; hash: string; unit: string; triangles: number; messages: number };
  recording: {
    analysed: boolean;
    state: string;
    messages_expected: number;
    messages_read: number;
    read_errors: number;
    dropped_by_recorder: number;
    recorder_gaps: number;
    duration_s: Num;
    file_bytes: number;
    topics: number;
    truncated: boolean;
    truncation_reason: string;
  };
}

const MAX_ITEMS = 5000;
const isObj = (x: unknown): x is Record<string, unknown> => typeof x === 'object' && x !== null && !Array.isArray(x);
const isArr = (x: unknown): x is unknown[] => Array.isArray(x);

/** Strict parse: anything that is not the documented shape is refused whole (null), never half-trusted. */
export function parseAnalysisReport(text: string): AnalysisReport | null {
  let j: unknown;
  try {
    j = JSON.parse(text);
  } catch {
    return null;
  }
  if (!isObj(j) || j['version'] !== 1 || (j['mode'] !== 'live' && j['mode'] !== 'recording')) return null;
  for (const k of ['channels', 'topics', 'devices', 'anomalies', 'correlations'] as const) {
    const v = j[k];
    if (!isArr(v) || v.length > MAX_ITEMS || v.some((e) => !isObj(e))) return null;
  }
  for (const k of ['source', 'basis'] as const) if (typeof j[k] !== 'string') return null;
  for (const k of ['messages', 'invalid_messages', 'anomalies_dropped'] as const) if (typeof j[k] !== 'number') return null;
  if (!isObj(j['anomaly_counts']) || !isObj(j['geometry']) || !isObj(j['recording'])) return null;
  for (const a of j['anomalies'] as Record<string, unknown>[]) {
    if (typeof a['category'] !== 'string' || typeof a['severity'] !== 'string' || !SEVERITIES.has(a['severity']) || typeof a['device'] !== 'string' || typeof a['sensor'] !== 'string' || typeof a['timestamp_ns'] !== 'number' || typeof a['explanation'] !== 'string') return null;
  }
  for (const d of j['devices'] as Record<string, unknown>[]) if (typeof d['id'] !== 'string') return null;
  for (const t of j['topics'] as Record<string, unknown>[]) if (typeof t['topic'] !== 'string') return null;
  for (const c of j['channels'] as Record<string, unknown>[]) if (typeof c['name'] !== 'string' || typeof c['device'] !== 'string' || !isObj(c['summary']) || !isArr(c['spark'])) return null;
  return j as unknown as AnalysisReport;
}

export function severityCounts(r: AnalysisReport): Record<Severity, number> {
  const out: Record<Severity, number> = { info: 0, warning: 0, critical: 0 };
  for (const a of r.anomalies) out[a.severity] += 1;
  return out;
}

export function anomalyTotal(r: AnalysisReport): number {
  return Object.values(r.anomaly_counts).reduce((s, n) => s + (typeof n === 'number' ? n : 0), 0);
}

/** Compact number formatting for tables; null (not computable) shows as an en dash. */
export function fmt(x: Num | undefined, digits = 3): string {
  if (x === null || x === undefined || !Number.isFinite(x)) return '–';
  if (x !== 0 && (Math.abs(x) >= 1e6 || Math.abs(x) < 1e-3)) return x.toExponential(2);
  return Number(x.toPrecision(digits + 1)).toString();
}
export const pct = (x: Num | undefined): string => (x === null || x === undefined ? '–' : `${(x * 100).toFixed(1)}%`);

/** One compared quantity. `delta` = b - a, null when either side is missing. */
export interface MetricDelta {
  label: string;
  a: Num;
  b: Num;
  delta: Num;
  estimate: boolean;
}

const delta = (label: string, a: Num | undefined, b: Num | undefined, estimate = false): MetricDelta => {
  const x = a ?? null;
  const y = b ?? null;
  return { label, a: x, b: y, delta: x !== null && y !== null ? y - x : null, estimate };
};

/** Side-by-side comparison of two reports of the same kind of data (typically two recordings): measured metrics, plus estimates flagged as such. */
export function compareReports(a: AnalysisReport, b: AnalysisReport): MetricDelta[] {
  const rows: MetricDelta[] = [];
  rows.push(delta('messages', a.messages, b.messages));
  rows.push(delta('duration (s)', a.recording.duration_s, b.recording.duration_s));
  rows.push(delta('anomalies (all)', anomalyTotal(a), anomalyTotal(b)));
  const sa = severityCounts(a);
  const sb = severityCounts(b);
  rows.push(delta('critical anomalies', sa.critical, sb.critical));
  rows.push(delta('warning anomalies', sa.warning, sb.warning));
  const devs = [...new Set([...a.devices.map((d) => d.id), ...b.devices.map((d) => d.id)])].sort();
  for (const id of devs) {
    const x = a.devices.find((d) => d.id === id);
    const y = b.devices.find((d) => d.id === id);
    rows.push(delta(`${id} availability`, x?.availability, y?.availability));
    rows.push(delta(`${id} faults`, x?.fault_count, y?.fault_count));
    rows.push(delta(`${id} recovery max (s)`, x?.recovery_max_s, y?.recovery_max_s));
    rows.push(delta(`${id} collisions`, x?.collisions, y?.collisions));
    rows.push(delta(`${id} close-range events`, x?.close_range_events, y?.close_range_events));
    rows.push(delta(`${id} sensor stability`, x?.sensor_stability_estimate, y?.sensor_stability_estimate, true));
  }
  const tops = [...new Set([...a.topics.map((t) => t.topic), ...b.topics.map((t) => t.topic)])].sort();
  for (const name of tops) {
    const x = a.topics.find((t) => t.topic === name);
    const y = b.topics.find((t) => t.topic === name);
    rows.push(delta(`${name} rate (Hz)`, x?.mean_hz, y?.mean_hz));
    rows.push(delta(`${name} latency p95 (ms)`, x?.latency_ms.p95, y?.latency_ms.p95));
    rows.push(delta(`${name} messages lost`, x?.sequence_lost, y?.sequence_lost));
  }
  return rows;
}
