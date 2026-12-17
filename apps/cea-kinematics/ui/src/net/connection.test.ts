import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { StudioConnection, type SocketLike } from './connection';
import { decodeFrame, encodeFrame, FrameType, makeFrame, type Frame } from '../protocol/frame';
import { encodeMessage } from '../protocol/message';
import { TelemetryStore } from '../store/telemetryStore';
import { FLEET, gps } from '../test/fixtures';

class FakeSocket implements SocketLike {
  binaryType = '';
  onopen: ((ev: unknown) => void) | null = null;
  onmessage: ((ev: { data: unknown }) => void) | null = null;
  onclose: ((ev: { code?: number; reason?: string }) => void) | null = null;
  onerror: ((ev: unknown) => void) | null = null;
  sent: Frame[] = [];
  closed = false;
  send(d: Uint8Array) {
    const f = decodeFrame(d);
    if (f) this.sent.push(f);
  }
  close() {
    this.closed = true;
  }
  open() {
    this.onopen?.({});
  }
  receive(f: Frame) {
    const b = encodeFrame(f);
    this.onmessage?.({ data: b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength) });
  }
  receiveRaw(data: unknown) {
    this.onmessage?.({ data });
  }
  drop(code = 1006, reason = '') {
    this.onclose?.({ code, reason });
  }
  last(type: number) {
    return [...this.sent].reverse().find((f) => f.type === type);
  }
}

const flush = async () => {
  for (let i = 0; i < 5; i++) await Promise.resolve();
};

describe('StudioConnection', () => {
  let sockets: FakeSocket[];
  let store: TelemetryStore;
  const make = (extra = {}) =>
    new StudioConnection({
      url: 'ws://127.0.0.1:8765/',
      token: 'tok',
      store,
      socketFactory: () => {
        const s = new FakeSocket();
        sockets.push(s);
        return s;
      },
      devicePollMs: 1000,
      requestTimeoutMs: 2000,
      backoffMs: [100, 800],
      ...extra,
    });
  const ackFor = (s: FakeSocket, type: number) => {
    const req = s.last(type)!;
    s.receive(makeFrame(FrameType.ack, { requestId: req.requestId }));
  };
  const connectAndAuth = async () => {
    const c = make();
    c.start();
    const s = sockets[0]!;
    s.open();
    await flush();
    ackFor(s, FrameType.auth);
    await flush();
    return { c, s };
  };

  beforeEach(() => {
    vi.useFakeTimers();
    sockets = [];
    store = new TelemetryStore(0, () => 0);
  });
  afterEach(() => vi.useRealTimers());

  it('authenticates first, then lists devices and subscribes to every advertised topic', async () => {
    const { s } = await connectAndAuth();
    expect(s.sent[0]!.type).toBe(FrameType.auth);
    expect(s.sent[0]!.text).toBe('tok');
    expect(store.status.phase).toBe('connected');
    const list = s.last(FrameType.listDevices)!;
    s.receive(makeFrame(FrameType.devices, { requestId: list.requestId, text: JSON.stringify(FLEET) }));
    await flush();
    expect(store.devices.map((d) => d.id)).toEqual(['rover-1', 'drone-1']);
    expect(s.sent.filter((f) => f.type === FrameType.subscribe).map((f) => f.topic).sort()).toEqual([
      '/drone-1/gps', '/drone-1/imu', '/rover-1/lidar',
    ]);
  });

  it('delivers streamed telemetry to the store and drops malformed or mismatched frames', async () => {
    const { s } = await connectAndAuth();
    const m = gps(1);
    s.receive(makeFrame(FrameType.data, { topic: m.topic, body: encodeMessage(m) }));
    expect(store.at(m.topic)?.timestampNs).toBe(m.timestampNs);
    s.receive(makeFrame(FrameType.data, { topic: '/other', body: encodeMessage(m) })); // topic mismatch
    s.receive(makeFrame(FrameType.data, { topic: m.topic, body: Uint8Array.from([1, 2, 3]) })); // bad message
    s.receiveRaw(new ArrayBuffer(5)); // bad frame
    s.receiveRaw('text'); // not binary
    expect(store.malformed).toBe(4);
    expect(store.buffer(m.topic)!.total).toBe(1);
  });

  it('does not retry after an authentication rejection', async () => {
    const c = make();
    c.start();
    const s = sockets[0]!;
    s.open();
    await flush();
    s.receive(makeFrame(FrameType.error, { requestId: s.last(FrameType.auth)!.requestId, text: 'bad token' }));
    await flush();
    expect(store.status.phase).toBe('rejected');
    expect(store.status.detail).toContain('bad token');
    expect(s.closed).toBe(true);
    await vi.advanceTimersByTimeAsync(60_000);
    expect(sockets).toHaveLength(1);
  });

  it('reconnects with exponential backoff after a drop and re-authenticates', async () => {
    const { s } = await connectAndAuth();
    s.drop(1006, 'network');
    expect(store.status.phase).toBe('disconnected');
    expect(store.status.detail).toContain('network');
    await vi.advanceTimersByTimeAsync(99);
    expect(sockets).toHaveLength(1);
    await vi.advanceTimersByTimeAsync(2);
    expect(sockets).toHaveLength(2); // first retry after 100 ms
    sockets[1]!.drop(); // fails again
    await vi.advanceTimersByTimeAsync(150);
    expect(sockets).toHaveLength(2);
    await vi.advanceTimersByTimeAsync(60);
    expect(sockets).toHaveLength(3); // second retry after 200 ms
    sockets[2]!.open();
    await flush();
    expect(sockets[2]!.sent[0]!.type).toBe(FrameType.auth); // fresh handshake each time
  });

  it('caps the backoff and stop() cancels pending retries and closes the socket', async () => {
    const c = make();
    c.start();
    for (let i = 0; i < 8; i++) {
      sockets.at(-1)!.drop();
      await vi.advanceTimersByTimeAsync(800);
    }
    expect(sockets.length).toBeGreaterThan(5);
    const n = sockets.length;
    c.stop();
    await vi.advanceTimersByTimeAsync(10_000);
    expect(sockets).toHaveLength(n);
    expect(store.status.phase).toBe('disconnected');
  });

  it('times out unanswered requests instead of hanging', async () => {
    const c = make();
    c.start();
    sockets[0]!.open();
    await vi.advanceTimersByTimeAsync(2500);
    expect(store.status.phase).toBe('rejected');
    expect(store.status.detail).toContain('timed out');
  });

  it('sends commands with args and returns the server decision', async () => {
    const { c, s } = await connectAndAuth();
    const p = c.command('drone-1', 'gps_dropout', { seconds: '10' });
    const req = s.last(FrameType.command)!;
    expect(req.topic).toBe('drone-1');
    expect(req.text).toBe('gps_dropout');
    expect(new TextDecoder().decode(req.body)).toBe('seconds=10');
    s.receive(makeFrame(FrameType.error, { requestId: req.requestId, text: 'denied by policy' }));
    expect(await p).toEqual({ ok: false, message: 'denied by policy' });
    const p2 = c.command('drone-1', 'drop_link');
    s.receive(makeFrame(FrameType.ack, { requestId: s.last(FrameType.command)!.requestId, text: 'link dropped' }));
    expect(await p2).toEqual({ ok: true, message: 'link dropped' });
    c.stop();
    expect(await c.command('x', 'y')).toEqual({ ok: false, message: 'not connected' });
  });

  it('survives a garbage device list', async () => {
    const { s } = await connectAndAuth();
    const list = s.last(FrameType.listDevices)!;
    s.receive(makeFrame(FrameType.devices, { requestId: list.requestId, text: '{not json' }));
    await flush();
    expect(store.malformed).toBe(1);
    expect(store.devices).toEqual([]);
  });

  it('creates and removes virtual devices through the server and refreshes the device list on success only', async () => {
    const { c, s } = await connectAndAuth();
    const before = s.sent.filter((f) => f.type === FrameType.listDevices).length;
    const p = c.createDevice('rover-2', 'rover', { seed: '7', 'lidar.rings': '8' });
    const req = s.last(FrameType.createDevice)!;
    expect(req.topic).toBe('rover-2');
    expect(req.text).toBe('rover');
    expect(new TextDecoder().decode(req.body).split(String.fromCharCode(10)).sort()).toEqual(['lidar.rings=8', 'seed=7']);
    s.receive(makeFrame(FrameType.error, { requestId: req.requestId, text: 'config.value config.lidar.rings: must be an integer in [1, 512]' }));
    expect(await p).toEqual({ ok: false, message: 'config.value config.lidar.rings: must be an integer in [1, 512]' });
    expect(s.sent.filter((f) => f.type === FrameType.listDevices).length).toBe(before); // a refusal changes nothing, so nothing is re-listed

    const p2 = c.createDevice('rover-2', 'rover');
    s.receive(makeFrame(FrameType.ack, { requestId: s.last(FrameType.createDevice)!.requestId, text: 'created' }));
    await flush();
    expect(s.sent.filter((f) => f.type === FrameType.listDevices).length).toBe(before + 1);
    const list = s.last(FrameType.listDevices)!;
    s.receive(makeFrame(FrameType.devices, { requestId: list.requestId, text: JSON.stringify(FLEET) }));
    expect(await p2).toEqual({ ok: true, message: 'created' });

    const p3 = c.removeDevice('rover-2');
    const rm = s.last(FrameType.removeDevice)!;
    expect(rm.topic).toBe('rover-2');
    s.receive(makeFrame(FrameType.error, { requestId: rm.requestId, text: 'denied' }));
    expect(await p3).toEqual({ ok: false, message: 'denied' });
    c.stop();
    expect(await c.createDevice('x', 'rover')).toEqual({ ok: false, message: 'not connected' });
    expect(await c.removeDevice('x')).toEqual({ ok: false, message: 'not connected' });
  });

  it('subscribes again to the topics of a device that was removed and re-created (no stale subscription state)', async () => {
    const { s } = await connectAndAuth();
    const answer = async (devices: unknown) => {
      await vi.advanceTimersByTimeAsync(1000);
      const list = s.last(FrameType.listDevices)!;
      s.receive(makeFrame(FrameType.devices, { requestId: list.requestId, text: JSON.stringify(devices) }));
      await flush();
    };
    const subs = (topic: string) => s.sent.filter((f) => f.type === FrameType.subscribe && f.topic === topic).length;
    s.receive(makeFrame(FrameType.devices, { requestId: s.last(FrameType.listDevices)!.requestId, text: JSON.stringify(FLEET) }));
    await flush();
    expect(subs('/drone-1/gps')).toBe(1);
    await answer(FLEET);                                   // an unchanged list never re-subscribes
    expect(subs('/drone-1/gps')).toBe(1);
    await answer(FLEET.filter((d) => d.id !== 'drone-1')); // removed
    expect(store.devices.map((d) => d.id)).toEqual(['rover-1']);
    await answer(FLEET);                                   // re-created under the same id
    expect(subs('/drone-1/gps')).toBe(2);
    expect(subs('/drone-1/imu')).toBe(2);
    expect(subs('/rover-1/lidar')).toBe(1);                // the device that stayed is untouched
  });

  it('refreshes the device list right after a state-changing command', async () => {
    const { c, s } = await connectAndAuth();
    const n = () => s.sent.filter((f) => f.type === FrameType.listDevices).length;
    const before = n();
    const p = c.command('drone-1', 'restart');
    s.receive(makeFrame(FrameType.ack, { requestId: s.last(FrameType.command)!.requestId, text: 'restarted' }));
    await p;
    await flush();
    expect(n()).toBe(before + 1);
    const p2 = c.command('drone-1', 'noop_query');
    s.receive(makeFrame(FrameType.ack, { requestId: s.last(FrameType.command)!.requestId }));
    await p2;
    await flush();
    expect(n()).toBe(before + 1);
  });

  it('lists the geometry available to this identity, and OGEN status, with a strictly validated reply', async () => {
    const { c, s } = await connectAndAuth();
    const listing = {
      meshes: [{ name: 'wall', origin: 'ogen-cad-document', unit: 'mm', frame: 'z-up', document: 'pai:cad.create:wall:abc', hash: 'f'.repeat(64), bytes: 7684 }],
      ogen: { state: 'available', detail: 'executable present; OGEN is started per request and is not running now', engine: '1.1.0', calls_ok: 2, calls_failed: 0 },
    };
    const p = c.listGeometry();
    const req = s.last(FrameType.listGeometry)!;
    expect(req.type).toBe(26);
    s.receive(makeFrame(FrameType.geometry, { requestId: req.requestId, text: JSON.stringify(listing) }));
    expect(await p).toEqual(listing);

    // a server without a geometry service answers with an error: no listing, and that is not "malformed"
    const before = store.malformed;
    const p2 = c.listGeometry();
    s.receive(makeFrame(FrameType.error, { requestId: s.last(FrameType.listGeometry)!.requestId, text: 'geometry unavailable' }));
    expect(await p2).toBeNull();
    expect(store.malformed).toBe(before);

    // anything that is not exactly the documented shape is refused whole and counted
    for (const bad of ['{not json', '[]', '{"meshes":[],"ogen":{"state":"exploded"}}', '{"meshes":[{"name":1}],"ogen":{"state":"available"}}', '{"meshes":"x","ogen":{"state":"available"}}', '{"meshes":[]}']) {
      const pb = c.listGeometry();
      s.receive(makeFrame(FrameType.geometry, { requestId: s.last(FrameType.listGeometry)!.requestId, text: bad }));
      expect(await pb).toBeNull();
    }
    expect(store.malformed).toBe(before + 6);
    c.stop();
    expect(await c.listGeometry()).toBeNull();
  });
});
