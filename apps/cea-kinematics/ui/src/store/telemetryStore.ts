import type { Message } from '../protocol/message';
import type {
  ConnectionStatus,
  ServerState,
  DeviceInfo,
  GpsPoint,
  PlaybackMode,
  TopicBuffer,
} from './types';

export const BUFFER_CAPS: Record<string, number> = { PointCloud: 120, CameraFrame: 120 };
export const DEFAULT_BUFFER_CAP = 1200;
export const TRACK_CAP = 5000;

export type TimeBasis = 'receive' | 'device';

/** The time a message is placed at on the shared timeline. */
export const timeOf = (m: Message, basis: TimeBasis): bigint => (basis === 'receive' ? m.receiveNs : m.timestampNs);
const ARRIVAL_KEEP_MS = 5000;

/**
 * Client-side telemetry state: bounded per-topic ring buffers, the device registry snapshot,
 * connection status and ONE playback cursor shared by every panel.
 *
 * This is a *live buffer*, not a recording: it holds the most recent messages only and is lost on
 * reload. Playback (pause/seek/speed) operates on that buffer. High-rate data never goes through
 * React state: panels read the buffers when the (coalesced) store notification fires.
 */
export class TelemetryStore {
  private listeners = new Set<() => void>();
  private pending: ReturnType<typeof setTimeout> | null = null;
  private topics = new Map<string, TopicBuffer>();
  private tracks = new Map<string, GpsPoint[]>();
  private _devices: DeviceInfo[] = [];
  private _status: ConnectionStatus = { phase: 'disconnected', detail: 'not connected' };
  private _mode: PlaybackMode = 'live';
  private _cursor: bigint | null = null;
  private _speed = 1;
  private _basis: TimeBasis = 'receive';
  private _loop = false;
  private _server: ServerState | null = null;
  staleDropped = 0;
  version = 0;
  malformed = 0;
  totalMessages = 0;

  constructor(private readonly coalesceMs = 50, private readonly clock: () => number = () => performance.now()) {}

  // ---- subscription (useSyncExternalStore-compatible) ----
  subscribe = (fn: () => void): (() => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };
  getVersion = (): number => this.version;

  private changed(): void {
    this.version++;
    if (this.pending !== null) return;
    this.pending = setTimeout(() => {
      this.pending = null;
      for (const l of [...this.listeners]) l();
    }, this.coalesceMs);
  }
  /** Flushes a coalesced notification immediately (tests, teardown). */
  flush(): void {
    if (this.pending !== null) clearTimeout(this.pending);
    this.pending = null;
    for (const l of [...this.listeners]) l();
  }
  dispose(): void {
    if (this.pending !== null) clearTimeout(this.pending);
    this.pending = null;
    this.listeners.clear();
  }

  // ---- connection + devices ----
  get status(): ConnectionStatus {
    return this._status;
  }
  setStatus(s: ConnectionStatus): void {
    this._status = s;
    this.changed();
  }
  get devices(): readonly DeviceInfo[] {
    return this._devices;
  }
  setDevices(d: DeviceInfo[]): void {
    this._devices = d;
    if (!this.inPlayback) {
      // A removed device must not leave stale telemetry behind. (During playback the buffers hold the *recording*,
      // whose devices may no longer exist live, so they are never pruned there.)
      const live = new Set<string>();
      for (const dev of d) for (const c of dev.capabilities ?? []) live.add(c.topic);
      for (const t of [...this.topics.keys()]) if (!live.has(t)) this.topics.delete(t);
      const ids = new Set(d.map((x) => x.id));
      for (const id of [...this.tracks.keys()]) if (!ids.has(id)) this.tracks.delete(id);
    }
    this.changed();
  }
  countMalformed(): void {
    this.malformed++;
    this.changed();
  }

  // ---- server mode (live / recording / playback) ----
  /** What the server last said about this connection; null until the first `state` frame. */
  get server(): ServerState | null {
    return this._server;
  }
  get inPlayback(): boolean {
    return this._server?.mode === 'playback';
  }
  /**
   * Applies a `state` frame. Entering/leaving playback, switching recording, or a new playback epoch (seek, jump, stop)
   * clears every buffered message first, so live data and replayed data (or two epochs) can never mix in the panels.
   */
  applyServerState(s: ServerState): void {
    const prev = this._server;
    this._server = s;
    const key = (x: ServerState | null) => (x && x.mode === 'playback' && x.playback ? `p:${x.playback.session}:${x.playback.epoch}` : 'live');
    if (key(prev) !== key(s)) this.resetData();
    this.changed();
  }
  /** Forgets server state and all data (new connection, or a deliberate reset). */
  clearServer(): void {
    this._server = null;
    this.resetData();
  }
  /** Drops every buffered message and the client-side playback position. */
  resetData(): void {
    this.topics.clear();
    this.tracks.clear();
    this._mode = 'live';
    this._cursor = null;
    this.changed();
  }
  /**
   * Whether a `data` frame belongs to what the client is showing: live frames carry no tag; replay frames carry
   * the recording id (`tag`) and the playback epoch they were produced in.
   */
  acceptsFrame(tag: string, epoch: bigint): boolean {
    const s = this._server;
    if (!s || s.mode === 'live') return tag === '';
    return tag === s.playback?.session && epoch === BigInt(s.playback.epoch);
  }

  // ---- telemetry ----
  push(m: Message): void {
    let b = this.topics.get(m.topic);
    if (!b) {
      b = { topic: m.topic, schema: m.schema, deviceId: m.deviceId, messages: [], total: 0, arrivals: [] };
      this.topics.set(m.topic, b);
    }
    const cap = BUFFER_CAPS[m.schema] ?? DEFAULT_BUFFER_CAP;
    b.messages.push(m);
    if (b.messages.length > cap + (cap >> 2)) b.messages.splice(0, b.messages.length - cap);
    b.total++;
    const now = this.clock();
    b.arrivals.push(now);
    while (b.arrivals.length > 0 && now - (b.arrivals[0] as number) > ARRIVAL_KEEP_MS) b.arrivals.shift();
    this.totalMessages++;
    if (m.schema === 'GpsFix') this.trackPoint(m);
    this.changed();
  }

  private trackPoint(m: Message): void {
    const lat = m.fields['latitude_deg'];
    const lon = m.fields['longitude_deg'];
    const alt = m.fields['altitude_m'];
    const fix = m.fields['fix_type'];
    if (typeof lat !== 'number' || typeof lon !== 'number' || !Number.isFinite(lat) || !Number.isFinite(lon)) return;
    let t = this.tracks.get(m.deviceId);
    if (!t) this.tracks.set(m.deviceId, (t = []));
    t.push({ tNs: m.timestampNs, rNs: m.receiveNs, lat, lon, alt: typeof alt === 'number' ? alt : 0, fixType: typeof fix === 'number' ? fix : 0 });
    if (t.length > TRACK_CAP + 500) t.splice(0, t.length - TRACK_CAP);
  }

  topicNames(): string[] {
    return [...this.topics.keys()].sort();
  }
  buffer(topic: string): TopicBuffer | undefined {
    return this.topics.get(topic);
  }
  topicsWithSchema(schema: string): string[] {
    return [...this.topics.values()].filter((b) => b.schema === schema).map((b) => b.topic).sort();
  }
  track(deviceId: string): readonly GpsPoint[] {
    return this.tracks.get(deviceId) ?? [];
  }
  /** The device's GPS track up to the cursor (the whole track when live). */
  trackUpTo(deviceId: string, cursor: bigint | null = this.cursorNs()): GpsPoint[] {
    const all = this.track(deviceId);
    if (cursor === null) return [...all];
    return all.filter((p) => (this._basis === 'receive' ? p.rNs : p.tNs) <= cursor);
  }
  /** Messages per second over the last 2 s of wall-clock arrivals. */
  rate(topic: string): number {
    const b = this.topics.get(topic);
    if (!b) return 0;
    const now = this.clock();
    return b.arrivals.filter((t) => now - t <= 2000).length / 2;
  }
  /** Milliseconds since the last message arrived on `topic` (Infinity if none). */
  ageMs(topic: string): number {
    const b = this.topics.get(topic);
    const last = b?.arrivals[b.arrivals.length - 1];
    return last === undefined ? Infinity : this.clock() - last;
  }

  // ---- time range + playback ----
  headNs(): bigint | null {
    let h: bigint | null = null;
    for (const b of this.topics.values()) {
      const m = b.messages[b.messages.length - 1];
      if (!m) continue;
      const mt = timeOf(m, this._basis);
      if (h === null || mt > h) h = mt;
    }
    return h;
  }
  tailNs(): bigint | null {
    let t: bigint | null = null;
    for (const b of this.topics.values()) {
      const m = b.messages[0];
      if (!m) continue;
      const mt = timeOf(m, this._basis);
      if (t === null || mt < t) t = mt;
    }
    return t;
  }
  get mode(): PlaybackMode {
    return this._mode;
  }
  get speed(): number {
    return this._speed;
  }
  get basis(): TimeBasis {
    return this._basis;
  }
  /** Switches the timeline between host receive time and device measurement time (returns to live). */
  setBasis(b: TimeBasis): void {
    if (b === this._basis) return;
    this._basis = b;
    this.goLive();
  }
  /** Time of a message on the current timeline. */
  timeOf = (m: Message): bigint => timeOf(m, this._basis);
  get loop(): boolean {
    return this._loop;
  }
  setLoop(on: boolean): void {
    this._loop = on;
    this.changed();
  }
  /** The nearest distinct message time before (-1) or after (+1) the cursor, across all topics. */
  neighbourTime(dir: -1 | 1): bigint | null {
    const c = this.cursorNs();
    if (c === null) return null;
    let best: bigint | null = null;
    for (const b of this.topics.values())
      for (const m of b.messages) {
        const t = this.timeOf(m);
        if (dir < 0 ? t < c && (best === null || t > best) : t > c && (best === null || t < best)) best = t;
      }
    return best;
  }
  /** Moves the cursor to the previous/next message time (pauses). */
  stepMessage(dir: -1 | 1): void {
    const t = this.neighbourTime(dir);
    if (t !== null) this.seek(t);
    else if (dir > 0) this.goLive();
  }

  /** The time every panel renders: the newest data when live, otherwise the playback cursor. */
  cursorNs(): bigint | null {
    return this._mode === 'live' ? this.headNs() : this._cursor;
  }
  pause(): void {
    if (this._mode === 'live') this._cursor = this.headNs();
    this._mode = this._cursor === null ? 'live' : 'paused';
    this.changed();
  }
  play(): void {
    if (this._mode === 'paused') {
      const head = this.headNs();
      this._mode = this._cursor !== null && head !== null && this._cursor < head ? 'playing' : 'live';
      if (this._mode === 'live') this._cursor = null;
    }
    this.changed();
  }
  goLive(): void {
    this._mode = 'live';
    this._cursor = null;
    this.changed();
  }
  setSpeed(speed: number): void {
    if (Number.isFinite(speed) && speed > 0 && speed <= 16) this._speed = speed;
    this.changed();
  }
  /** Moves the cursor (clamped to the buffered range) and pauses. */
  seek(ns: bigint): void {
    const lo = this.tailNs();
    const hi = this.headNs();
    if (lo === null || hi === null) return;
    this._cursor = ns < lo ? lo : ns > hi ? hi : ns;
    this._mode = 'paused';
    this.changed();
  }
  step(deltaNs: bigint): void {
    const c = this.cursorNs();
    if (c !== null) this.seek(c + deltaNs);
  }
  /** Advances the cursor in `playing` mode by dtMs of wall time x speed; reaching the head returns to live. */
  tick(dtMs: number): void {
    if (this._mode !== 'playing' || this._cursor === null || !(dtMs > 0)) return;
    const head = this.headNs();
    const next = this._cursor + BigInt(Math.round(dtMs * 1e6 * this._speed));
    if (head === null || next >= head) {
      const tail = this.tailNs();
      if (this._loop && tail !== null) {
        this._cursor = tail;
        this.changed();
        return;
      }
      this.goLive();
      return;
    }
    this._cursor = next;
    this.changed();
  }

  /** Newest message on `topic` at or before the cursor. */
  at(topic: string, cursor: bigint | null = this.cursorNs()): Message | undefined {
    const b = this.topics.get(topic);
    if (!b || b.messages.length === 0) return undefined;
    if (cursor === null) return b.messages[b.messages.length - 1];
    return atOrBefore(b.messages, cursor, this._basis);
  }
  /** Messages on `topic` with from <= timestamp <= to (oldest first). */
  window(topic: string, fromNs: bigint, toNs: bigint): Message[] {
    const b = this.topics.get(topic);
    if (!b) return [];
    return b.messages.filter((m) => {
      const t = timeOf(m, this._basis);
      return t >= fromNs && t <= toNs;
    });
  }
}

/** Binary search for the newest message with timestamp <= t (buffers are in arrival order). */
export function atOrBefore(messages: readonly Message[], t: bigint, basis: TimeBasis = 'device'): Message | undefined {
  let lo = 0;
  let hi = messages.length - 1;
  let best = -1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (timeOf(messages[mid] as Message, basis) <= t) {
      best = mid;
      lo = mid + 1;
    } else hi = mid - 1;
  }
  return best < 0 ? undefined : messages[best];
}
