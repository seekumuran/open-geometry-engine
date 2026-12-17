import type { Message } from '../protocol/message';

export interface DeviceCapability {
  kind: string;
  name: string;
  topic: string;
  schema: string;
  frame_id: string;
  rate_hz: number;
}

export interface DeviceInfo {
  id: string;
  type: string;
  tenant: string;
  name: string;
  state: string; // registered | connected | active | faulted | retired
  revision: number;
  health: { level: string; message: string; updated_ns: number };
  metadata: Record<string, string>;
  config: Record<string, string>;
  capabilities: DeviceCapability[];
}

/** One geometry the server can load into a virtual device (a manifest, not the mesh itself). */
export interface GeometryEntry {
  name: string;
  origin: string; // ogen-cad-document | external-stl
  unit: string; // the source unit declared in the manifest
  frame: string; // the source frame declared in the manifest (z-up | y-up)
  document: string; // the OGEN document reference, if any
  hash: string; // content hash of the converted mesh
  bytes: number;
}

/** OGEN is optional and started per request: "available" means "the executable is present", never "running". */
export type OgenState = 'not-configured' | 'unavailable' | 'available' | 'busy' | 'failed';
export interface OgenStatus {
  state: OgenState;
  detail: string;
  engine: string;
  calls_ok: number;
  calls_failed: number;
}
export interface GeometryListing {
  meshes: GeometryEntry[];
  ogen: OgenStatus;
}

export type ConnectionPhase = 'disconnected' | 'connecting' | 'authenticating' | 'connected' | 'rejected' | 'error';

export interface ConnectionStatus {
  phase: ConnectionPhase;
  detail: string;
}

/** Where the data came from, taken from the message metadata `source` (never assumed). */
export type DataSource = 'simulated' | 'mock' | 'recorded' | 'hardware' | 'unlabelled';

export function sourceOf(m: Message | undefined | null): DataSource {
  const s = m?.metadata['source'];
  return s === 'simulated' || s === 'mock' || s === 'recorded' || s === 'hardware' ? s : 'unlabelled';
}

export interface TopicBuffer {
  topic: string;
  schema: string;
  deviceId: string;
  messages: Message[]; // oldest first, bounded
  total: number; // messages ever received on this topic
  arrivals: number[]; // wall-clock arrival times (ms), last few seconds
}

export interface GpsPoint {
  tNs: bigint; // device time
  rNs: bigint; // receive time
  lat: number;
  lon: number;
  alt: number;
  fixType: number;
}

export type PlaybackMode = 'live' | 'paused' | 'playing';

// ---- recording / playback state pushed by the server (`state` frames) ---------------------------------------------------------

export type RecorderState = 'idle' | 'recording' | 'degraded' | 'failed';

export interface RecordingStatus {
  state: RecorderState;
  session: string;
  label: string;
  started_unix_ms: number;
  messages: number;
  bytes: number;
  dropped: number;
  queue: number;
  max_queue: number;
  max_write_us: number;
  last_error: string;
}

export interface SessionTopic {
  topic: string;
  schema: string;
  device_id: string;
  frame_id: string;
  count: number;
}

/** A stored recording session. 64-bit times arrive as decimal strings (JSON numbers are doubles). */
export interface RecordingSession {
  id: string;
  label: string;
  tenant: string;
  created_unix_ms: number;
  start_ns: string;
  end_ns: string;
  message_count: number;
  dropped: number;
  file_bytes: number;
  version: number;
  state: 'finalized' | 'recovered';
  gaps: number;
  topics: SessionTopic[];
}

export type PlayState = 'stopped' | 'paused' | 'playing' | 'ended';

export interface PlaybackState {
  session: string;
  state: PlayState;
  position_ns: string;
  start_ns: string;
  end_ns: string;
  speed: number;
  epoch: number;
  messages: number;
  next: number;
  error: string;
  info: RecordingSession;
}

export interface ServerState {
  mode: 'live' | 'playback';
  recording: RecordingStatus;
  playback?: PlaybackState;
}

const isObj = (v: unknown): v is Record<string, unknown> => typeof v === 'object' && v !== null && !Array.isArray(v);

/** Parses and shape-checks a `state` frame's JSON; null for anything unexpected (never trusted blindly). */
export function parseServerState(text: string): ServerState | null {
  let j: unknown;
  try {
    j = JSON.parse(text);
  } catch {
    return null;
  }
  if (!isObj(j) || (j['mode'] !== 'live' && j['mode'] !== 'playback') || !isObj(j['recording'])) return null;
  const r = j['recording'];
  if (!['idle', 'recording', 'degraded', 'failed'].includes(String(r['state'])) || typeof r['messages'] !== 'number') return null;
  const out: ServerState = { mode: j['mode'], recording: r as unknown as RecordingStatus };
  if (j['mode'] === 'playback') {
    const p = j['playback'];
    if (!isObj(p) || typeof p['session'] !== 'string' || typeof p['epoch'] !== 'number' || typeof p['position_ns'] !== 'string' || !isObj(p['info'])) return null;
    if (!['stopped', 'paused', 'playing', 'ended'].includes(String(p['state']))) return null;
    out.playback = p as unknown as PlaybackState;
  }
  return out;
}

export function parseSessions(text: string): RecordingSession[] | null {
  let j: unknown;
  try {
    j = JSON.parse(text);
  } catch {
    return null;
  }
  if (!isObj(j) || !Array.isArray(j['sessions'])) return null;
  return j['sessions'].filter((s): s is RecordingSession => isObj(s) && typeof s['id'] === 'string' && typeof s['start_ns'] === 'string') as RecordingSession[];
}
