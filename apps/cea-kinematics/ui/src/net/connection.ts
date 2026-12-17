import { decodeFrame, encodeFrame, FrameType, makeFrame, type Frame } from '../protocol/frame';
import { parseAnalysisReport, type AnalysisReport } from '../lib/analysis';
import { decodeMessage } from '../protocol/message';
import type { TelemetryStore } from '../store/telemetryStore';
import { parseServerState, parseSessions, type DeviceInfo, type GeometryEntry, type GeometryListing, type OgenState, type OgenStatus, type RecordingSession } from '../store/types';

/** The subset of the WebSocket API the connection needs (lets tests inject a fake). */
export interface SocketLike {
  binaryType: string;
  onopen: ((ev: unknown) => void) | null;
  onmessage: ((ev: { data: unknown }) => void) | null;
  onclose: ((ev: { code?: number; reason?: string }) => void) | null;
  onerror: ((ev: unknown) => void) | null;
  send(data: Uint8Array): void;
  close(code?: number, reason?: string): void;
}
export type SocketFactory = (url: string) => SocketLike;

export interface ConnectionOptions {
  url: string;
  token: string;
  store: TelemetryStore;
  socketFactory?: SocketFactory;
  devicePollMs?: number;
  requestTimeoutMs?: number;
  backoffMs?: [number, number];
}

interface Pending {
  resolve: (f: Frame) => void;
  timer: ReturnType<typeof setTimeout>;
}

const MAX_INBOUND = 80 * 1024 * 1024;

/**
 * One Studio server connection: authenticate -> list devices -> subscribe to every advertised
 * capability topic -> stream. Reconnects with exponential backoff, except after an authentication
 * rejection (a wrong or expired token is not retried). Malformed inbound frames are counted and
 * dropped; they never reach the store.
 */
const OGEN_STATES = new Set(['not-configured', 'unavailable', 'available', 'busy', 'failed']);

/** Strict parse of the server's geometry listing: anything that is not exactly the documented shape is refused whole. */
export function parseGeometryListing(text: string): GeometryListing | null {
  let j: unknown;
  try {
    j = JSON.parse(text);
  } catch {
    return null;
  }
  if (typeof j !== 'object' || j === null) return null;
  const o = j as { meshes?: unknown; ogen?: unknown };
  if (!Array.isArray(o.meshes) || o.meshes.length > 1000 || typeof o.ogen !== 'object' || o.ogen === null) return null;
  const meshes: GeometryEntry[] = [];
  for (const m of o.meshes as Record<string, unknown>[]) {
    if (typeof m !== 'object' || m === null) return null;
    const { name, origin, unit, frame, document, hash, bytes } = m;
    if (typeof name !== 'string' || typeof origin !== 'string' || typeof unit !== 'string' || typeof frame !== 'string' || typeof document !== 'string' || typeof hash !== 'string' || typeof bytes !== 'number') return null;
    meshes.push({ name, origin, unit, frame, document, hash, bytes });
  }
  const g = o.ogen as Record<string, unknown>;
  if (typeof g['state'] !== 'string' || !OGEN_STATES.has(g['state'])) return null;
  const ogen: OgenStatus = {
    state: g['state'] as OgenState,
    detail: typeof g['detail'] === 'string' ? g['detail'] : '',
    engine: typeof g['engine'] === 'string' ? g['engine'] : '',
    calls_ok: typeof g['calls_ok'] === 'number' ? g['calls_ok'] : 0,
    calls_failed: typeof g['calls_failed'] === 'number' ? g['calls_failed'] : 0,
  };
  return { meshes, ogen };
}

/** Commands whose effect shows up in the device list (state, health, config). */
const STATE_CHANGING = new Set(['drop_link', 'reconnect', 'restart', 'configure', 'stop', 'start', 'inject_fault', 'clear_fault', 'gps_dropout']);

export class StudioConnection {
  private ws: SocketLike | null = null;
  private stopped = true;
  private nextId = 2n; // 1 is the auth request
  private pending = new Map<bigint, Pending>();
  private subscribed = new Set<string>();
  private pollTimer: ReturnType<typeof setInterval> | null = null;
  private retryTimer: ReturnType<typeof setTimeout> | null = null;
  private attempt = 0;
  private readonly opt: Required<Omit<ConnectionOptions, 'socketFactory'>> & { socketFactory: SocketFactory };

  constructor(options: ConnectionOptions) {
    this.opt = {
      devicePollMs: 1000,
      requestTimeoutMs: 5000,
      backoffMs: [500, 5000],
      socketFactory: (url) => new WebSocket(url) as unknown as SocketLike,
      ...options,
    };
  }

  start(): void {
    this.stopped = false;
    this.attempt = 0;
    this.open();
  }

  stop(): void {
    this.stopped = true;
    this.teardown();
    this.opt.store.setStatus({ phase: 'disconnected', detail: 'disconnected' });
  }

  private teardown(): void {
    if (this.retryTimer) clearTimeout(this.retryTimer);
    if (this.pollTimer) clearInterval(this.pollTimer);
    this.retryTimer = this.pollTimer = null;
    for (const p of this.pending.values()) {
      clearTimeout(p.timer);
      p.resolve(makeFrame(FrameType.error, { text: 'connection closed' }));
    }
    this.pending.clear();
    this.subscribed.clear();
    const ws = this.ws;
    this.ws = null;
    if (ws) {
      ws.onopen = ws.onmessage = ws.onclose = ws.onerror = null;
      try {
        ws.close(1000, 'client closing');
      } catch {
        /* already closed */
      }
    }
  }

  private open(): void {
    const { store, url, socketFactory } = this.opt;
    store.setStatus({ phase: 'connecting', detail: `connecting to ${url}` });
    let ws: SocketLike;
    try {
      ws = socketFactory(url);
    } catch (e) {
      store.setStatus({ phase: 'error', detail: `cannot open socket: ${String(e)}` });
      this.scheduleRetry();
      return;
    }
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    ws.onopen = () => void this.handshake(ws);
    ws.onmessage = (ev) => this.onData(ev.data);
    ws.onerror = () => undefined; // onclose follows and carries the outcome
    ws.onclose = (ev) => this.onClosed(ws, ev);
  }

  private async handshake(ws: SocketLike): Promise<void> {
    const { store, token } = this.opt;
    store.setStatus({ phase: 'authenticating', detail: 'authenticating' });
    const reply = await this.request(makeFrame(FrameType.auth, { text: token }), 1n);
    if (this.ws !== ws) return;
    if (reply.type !== FrameType.ack) {
      store.setStatus({ phase: 'rejected', detail: `authentication rejected: ${reply.text}` });
      this.stopped = true; // never retry a rejected credential
      this.teardown();
      return;
    }
    this.attempt = 0;
    store.clearServer();  // a new connection starts live, whatever the previous one was doing
    store.setStatus({ phase: 'connected', detail: 'connected' });
    await this.refreshDevices();
    this.pollTimer = setInterval(() => void this.refreshDevices(), this.opt.devicePollMs);
  }

  private async refreshDevices(): Promise<void> {
    const ws = this.ws;
    if (!ws) return;
    const reply = await this.request(makeFrame(FrameType.listDevices), this.nextId++);
    if (this.ws !== ws || reply.type !== FrameType.devices) return;
    let devices: DeviceInfo[];
    try {
      const parsed: unknown = JSON.parse(reply.text);
      if (!Array.isArray(parsed)) return;
      devices = parsed as DeviceInfo[];
    } catch {
      this.opt.store.countMalformed();
      return;
    }
    this.opt.store.setDevices(devices);
    // A removed device's topics are closed on the server: forget them, so a re-created device (same id) is subscribed afresh.
    const live = new Set<string>();
    for (const d of devices) for (const c of d.capabilities ?? []) if (typeof c.topic === 'string') live.add(c.topic);
    for (const t of [...this.subscribed]) if (!live.has(t)) this.subscribed.delete(t);
    for (const t of live) {
      if (this.subscribed.has(t)) continue;
      this.subscribed.add(t);
      this.send(makeFrame(FrameType.subscribe, { topic: t, requestId: this.nextId++ }));
    }
  }

  /** Creates a virtual device on the server (validated there; the reply text names every rejected key). */
  async createDevice(id: string, type: string, config: Record<string, string> = {}): Promise<{ ok: boolean; message: string }> {
    if (!this.ws) return { ok: false, message: 'not connected' };
    const body = new TextEncoder().encode(Object.entries(config).map(([k, v]) => `${k}=${v}`).join('\n'));
    const r = await this.request(makeFrame(FrameType.createDevice, { topic: id, text: type, body }), this.nextId++);
    if (r.type === FrameType.ack) await this.refreshDevices();
    return { ok: r.type === FrameType.ack, message: r.text || (r.type === FrameType.ack ? 'created' : 'failed') };
  }

  /** The geometries available to this identity and OGEN's status. Null when the server has no geometry service or the reply is malformed. */
  async listGeometry(): Promise<GeometryListing | null> {
    if (!this.ws) return null;
    const r = await this.request(makeFrame(FrameType.listGeometry), this.nextId++);
    if (r.type !== FrameType.geometry) return null;
    const parsed = parseGeometryListing(r.text);
    if (!parsed) this.opt.store.countMalformed();
    return parsed;
  }

  /**
   * Intelligence: a bounded analysis of live telemetry (`kind` 'live', what this identity may subscribe to) or of a stored session
   * ('recording', read-only on the server). The two never mix: each reply says which it is. Never throws; a refusal carries the text.
   */
  async analyze(kind: 'live' | 'recording', id = ''): Promise<{ ok: boolean; report: AnalysisReport | null; text: string }> {
    if (!this.ws) return { ok: false, report: null, text: 'not connected' };
    const r = await this.request(makeFrame(FrameType.analyze, { topic: id, text: kind }), this.nextId++, kind === 'recording' ? 60000 : this.opt.requestTimeoutMs);
    if (r.type !== FrameType.analysis) return { ok: false, report: null, text: r.text || 'analysis refused' };
    const report = parseAnalysisReport(r.text);
    if (!report) {
      this.opt.store.countMalformed();
      return { ok: false, report: null, text: 'malformed analysis report' };
    }
    return { ok: true, report, text: '' };
  }

  /** Removes a device (its topics are closed on the server). */
  async removeDevice(id: string): Promise<{ ok: boolean; message: string }> {
    if (!this.ws) return { ok: false, message: 'not connected' };
    const r = await this.request(makeFrame(FrameType.removeDevice, { topic: id }), this.nextId++);
    if (r.type === FrameType.ack) await this.refreshDevices();
    return { ok: r.type === FrameType.ack, message: r.text || (r.type === FrameType.ack ? 'removed' : 'failed') };
  }

  /** Sends a device command; resolves with the server's decision (policy denials included). */
  async command(deviceId: string, name: string, args: Record<string, string> = {}): Promise<{ ok: boolean; message: string }> {
    if (!this.ws) return { ok: false, message: 'not connected' };
    const body = new TextEncoder().encode(Object.entries(args).map(([k, v]) => `${k}=${v}`).join('\n'));
    const r = await this.request(makeFrame(FrameType.command, { topic: deviceId, text: name, body }), this.nextId++);
    if (r.type === FrameType.ack && STATE_CHANGING.has(name)) void this.refreshDevices();  // show the new state without waiting for the poll
    return { ok: r.type === FrameType.ack, message: r.text || (r.type === FrameType.ack ? 'ok' : 'failed') };
  }

  // ---- recording and playback (server side; every call is policy-checked and audited by the server) ----
  private async rpc(type: (typeof FrameType)[keyof typeof FrameType], init: { topic?: string; text?: string; body?: Uint8Array } = {}): Promise<Frame> {
    if (!this.ws) return makeFrame(FrameType.error, { text: 'not connected' });
    return this.request(makeFrame(type, init), this.nextId++);
  }
  private static result(r: Frame): { ok: boolean; text: string } {
    return { ok: r.type === FrameType.ack, text: r.text };
  }
  async recordStart(label: string) {
    return StudioConnection.result(await this.rpc(FrameType.recordStart, { text: label }));
  }
  async recordStop() {
    return StudioConnection.result(await this.rpc(FrameType.recordStop));
  }
  async listRecordings(): Promise<{ ok: boolean; sessions: RecordingSession[]; text: string }> {
    const r = await this.rpc(FrameType.listRecordings);
    if (r.type !== FrameType.recordings) return { ok: false, sessions: [], text: r.text };
    const sessions = parseSessions(r.text);
    if (!sessions) {
      this.opt.store.countMalformed();
      return { ok: false, sessions: [], text: 'malformed recordings list' };
    }
    return { ok: true, sessions, text: '' };
  }
  async openRecording(id: string) {
    return StudioConnection.result(await this.rpc(FrameType.openRecording, { topic: id }));
  }
  async closeRecording() {
    return StudioConnection.result(await this.rpc(FrameType.closeRecording));
  }
  async playback(command: string, args: Record<string, string> = {}) {
    const body = new TextEncoder().encode(Object.entries(args).map(([k, v]) => `${k}=${v}`).join('\n'));
    return StudioConnection.result(await this.rpc(FrameType.playback, { text: command, body }));
  }

  private request(f: Frame, id: bigint, timeoutMs = this.opt.requestTimeoutMs): Promise<Frame> {
    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        this.pending.delete(id);
        resolve(makeFrame(FrameType.error, { text: 'request timed out' }));
      }, timeoutMs);
      this.pending.set(id, { resolve, timer });
      this.send({ ...f, requestId: id });
    });
  }

  private send(f: Frame): void {
    try {
      this.ws?.send(encodeFrame(f));
    } catch {
      /* the close handler reports the failure */
    }
  }

  private onData(data: unknown): void {
    const { store } = this.opt;
    if (!(data instanceof ArrayBuffer) || data.byteLength > MAX_INBOUND) {
      store.countMalformed();
      return;
    }
    const f = decodeFrame(new Uint8Array(data));
    if (!f) {
      store.countMalformed();
      return;
    }
    if (f.type === FrameType.state) {
      const st = parseServerState(f.text);
      if (st) store.applyServerState(st);
      else store.countMalformed();
      return;
    }
    if (f.type === FrameType.data) {
      if (!store.acceptsFrame(f.text, f.requestId)) {
        store.staleDropped++; // a frame from another mode or epoch: never shown
        return;
      }
      const m = decodeMessage(f.body);
      if (!m || m.topic !== f.topic) {
        store.countMalformed();
        return;
      }
      store.push(m);
      return;
    }
    const p = this.pending.get(f.requestId);
    if (p) {
      clearTimeout(p.timer);
      this.pending.delete(f.requestId);
      p.resolve(f);
    }
  }

  private onClosed(ws: SocketLike, ev: { code?: number; reason?: string }): void {
    if (this.ws !== ws) return;
    const { store } = this.opt;
    const why = ev.reason ? `${ev.reason} (${ev.code ?? 0})` : `closed (${ev.code ?? 0})`;
    this.teardown();
    if (this.stopped) return;
    store.setStatus({ phase: 'disconnected', detail: `connection lost: ${why}` });
    this.scheduleRetry();
  }

  private scheduleRetry(): void {
    if (this.stopped) return;
    const [min, max] = this.opt.backoffMs;
    const delay = Math.min(max, min * 2 ** this.attempt++);
    this.retryTimer = setTimeout(() => {
      this.retryTimer = null;
      if (!this.stopped) this.open();
    }, delay);
  }
}
