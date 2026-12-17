// End-to-end: the real TypeScript client stack (StudioConnection + TelemetryStore) against the real
// C++ cea-studio-server (policy, ledger, registry, bus, simulators). Waits are event-driven
// (poll-until-condition with a generous cap), never fixed sleeps.
// Skipped, with a visible reason, when the server binary has not been built.

import { type ChildProcess, spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import { resolve } from 'node:path';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { StudioConnection, type SocketLike } from '../src/net/connection';
import { encodeFrame, FrameType, makeFrame } from '../src/protocol/frame';
import { TelemetryStore } from '../src/store/telemetryStore';
import { decodePointCloud } from '../src/lib/pointcloud';

const ORIGIN = 'http://localhost:5173';
const exe =
  process.env['CEA_STUDIO_SERVER'] ??
  resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/studio/cea-studio-server' + (process.platform === 'win32' ? '.exe' : ''));
const have = existsSync(exe);
if (!have) console.warn(`[integration] SKIPPED: server binary not found at ${exe} (build target cea-studio-server)`);

let proc: ChildProcess;
let url = '';
let viewer = '';
let operator = '';

async function until(cond: () => boolean, what: string, ms = 15000): Promise<void> {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (cond()) return;
    await new Promise((r) => setTimeout(r, 25));
  }
  throw new Error(`timed out waiting for ${what}`);
}

const factory = (origin = ORIGIN) => (u: string): SocketLike =>
  new (WebSocket as unknown as new (u: string, o: unknown) => SocketLike)(u, { headers: { Origin: origin } });

function client(token: string, origin = ORIGIN) {
  const store = new TelemetryStore(0);
  const conn = new StudioConnection({ url, token, store, socketFactory: factory(origin), devicePollMs: 100, backoffMs: [100, 400] });
  conn.start();
  return { store, conn };
}

beforeAll(async () => {
  if (!have) return;
  proc = spawn(exe, ['--port', '0'], { stdio: ['ignore', 'pipe', 'inherit'] });
  const line = await new Promise<string>((res, rej) => {
    let buf = '';
    proc.stdout!.on('data', (d: Buffer) => {
      buf += d.toString();
      const i = buf.indexOf('\n');
      if (i >= 0) res(buf.slice(0, i));
    });
    proc.on('exit', (c) => rej(new Error(`server exited early (${c})`)));
    setTimeout(() => rej(new Error('server did not start')), 20000);
  });
  const info = JSON.parse(line) as { port: number; viewer_token: string; operator_token: string };
  url = `ws://127.0.0.1:${info.port}/`;
  viewer = info.viewer_token;
  operator = info.operator_token;
}, 30000);

afterAll(() => {
  proc?.kill();
});

describe.skipIf(!have)('Studio server end to end', () => {
  it('authenticates, lists the simulated fleet and streams every advertised topic', async () => {
    const { store, conn } = client(viewer);
    await until(() => store.devices.length === 3 && store.topicNames().length >= 7, 'fleet + telemetry');
    expect(store.status.phase).toBe('connected');
    expect(store.devices.map((d) => d.id).sort()).toEqual(['drone-1', 'rover-1', 'sensor-1']);
    expect(store.topicNames()).toEqual(
      ['/drone-1/gps', '/drone-1/imu', '/drone-1/status', '/rover-1/lidar', '/rover-1/status', '/sensor-1/sensor', '/sensor-1/status'].sort(),
    );
    for (const t of store.topicNames()) expect(store.at(t, null)!.metadata['source']).toBe('simulated');
    conn.stop();
  });

  it('delivers well-formed synthetic LiDAR (with intensity) and GPS data with device timestamps', async () => {
    const { store, conn } = client(viewer);
    await until(() => store.buffer('/rover-1/lidar') !== undefined && (store.buffer('/drone-1/gps')?.total ?? 0) >= 3, 'telemetry');
    const lidar = store.at('/rover-1/lidar', null)!;
    const cloud = decodePointCloud(lidar)!;
    const xyz = cloud.xyz;
    expect(xyz.length / 3).toBeGreaterThan(6000);
    expect(lidar.frameId).toBe('rover_lidar');
    let minZ = Infinity;
    let maxZ = -Infinity;
    for (let i = 2; i < xyz.length; i += 3) {
      minZ = Math.min(minZ, xyz[i]!);
      maxZ = Math.max(maxZ, xyz[i]!);
    }
    expect(minZ).toBeGreaterThan(-1.9); // nothing below the ground plane
    expect(minZ).toBeLessThan(-1.7); // ground returns exist
    expect(maxZ).toBeGreaterThan(3); // facades and trees rise above the sensor
    expect(cloud.intensity).not.toBeNull();
    expect(Math.max(...cloud.intensity!)).toBeGreaterThan(0.7); // retro-reflective lane paint
    expect(Math.min(...cloud.intensity!)).toBeGreaterThanOrEqual(0);
    const fix = store.at('/drone-1/gps', null)!;
    expect(fix.fields['latitude_deg']).toBeGreaterThan(12.9);
    expect(fix.fields['latitude_deg']).toBeLessThan(13.0);
    const skewMs = Math.abs(Number(fix.timestampNs / 1_000_000n) - Date.now());
    expect(skewMs).toBeLessThan(60_000);
    expect(store.track('drone-1').length).toBeGreaterThanOrEqual(3);
    // sequence numbers are assigned by the bus and increase
    const seqs = store.buffer('/drone-1/gps')!.messages.map((m) => m.sequence);
    expect(seqs.every((s, i) => i === 0 || s > seqs[i - 1]!)).toBe(true);
    conn.stop();
  });

  it('keeps client buffers bounded under continuous streaming', async () => {
    const { store, conn } = client(viewer);
    await until(() => (store.buffer('/rover-1/lidar')?.total ?? 0) >= 12, 'lidar stream');
    expect(store.buffer('/rover-1/lidar')!.messages.length).toBeLessThanOrEqual(150);
    expect(store.malformed).toBe(0);
    conn.stop();
  });

  it('enforces policy: a viewer cannot inject faults, an operator can', async () => {
    const v = client(viewer);
    const o = client(operator);
    await until(() => v.store.status.phase === 'connected' && o.store.status.phase === 'connected', 'both connected');
    const denied = await v.conn.command('drone-1', 'gps_dropout', { seconds: '30' });
    expect(denied.ok).toBe(false);
    expect(denied.message.toLowerCase()).toContain('denied');
    const bad = await o.conn.command('drone-1', 'gps_dropout', { seconds: 'abc' });
    expect(bad.ok).toBe(false);
    const ok = await o.conn.command('drone-1', 'gps_dropout', { seconds: '30' });
    expect(ok.ok).toBe(true);
    await until(() => o.store.at('/drone-1/gps', null)?.fields['fix_type'] === 0, 'GPS fix lost');
    await until(() => v.store.at('/drone-1/gps', null)?.fields['fix_type'] === 0, 'viewer sees the same data');
    await until(() => v.store.devices.find((d) => d.id === 'drone-1')?.health.level === 'warning', 'health warning');
    v.conn.stop();
    o.conn.stop();
  });

  it('shows a dropped link as faulted and recovers with reconnect', async () => {
    const o = client(operator);
    await until(() => o.store.devices.length === 3 && (o.store.buffer('/rover-1/lidar')?.total ?? 0) > 0, 'ready');
    expect((await o.conn.command('rover-1', 'drop_link')).ok).toBe(true);
    await until(() => o.store.devices.find((d) => d.id === 'rover-1')?.state === 'faulted', 'faulted state');
    const total = o.store.buffer('/rover-1/lidar')!.total;
    expect((await o.conn.command('rover-1', 'drop_link')).ok).toBe(false); // refused: not active
    expect((await o.conn.command('rover-1', 'reconnect')).ok).toBe(true);
    await until(() => o.store.devices.find((d) => d.id === 'rover-1')?.state === 'active', 'active again');
    await until(() => o.store.buffer('/rover-1/lidar')!.total > total, 'telemetry resumes');
    o.conn.stop();
  });

  it('rejects a bad token and does not retry', async () => {
    const { store, conn } = client('not-a-token');
    await until(() => store.status.phase === 'rejected', 'rejection');
    expect(store.devices).toEqual([]);
    await new Promise((r) => setTimeout(r, 600)); // longer than the retry backoff: still rejected, not reconnecting
    expect(store.status.phase).toBe('rejected');
    conn.stop();
  });

  it('refuses a foreign Origin (cross-site WebSocket hijacking)', async () => {
    const { store, conn } = client(viewer, 'http://evil.example');
    await until(() => store.status.phase === 'disconnected' && store.status.detail.includes('lost'), 'close', 8000);
    expect(store.devices).toEqual([]);
    expect(store.totalMessages).toBe(0);
    conn.stop();
  });

  it('closes connections that send garbage, text or oversized frames, and keeps serving others', async () => {
    const good = client(viewer);
    await until(() => good.store.status.phase === 'connected', 'good client');
    const open = (): Promise<SocketLike> =>
      new Promise((res) => {
        const s = factory()(url);
        s.onopen = () => res(s);
      });
    const closed = (s: SocketLike): Promise<void> => new Promise((res) => (s.onclose = () => res()));

    const garbage = await open();
    const g = closed(garbage);
    for (let i = 0; i < 3; i++) garbage.send(Uint8Array.from([1, 2, 3, 4]));
    await g;

    const text = await open();
    const t = closed(text);
    (text as unknown as { send(s: string): void }).send('hello');
    await t;

    const big = await open();
    const b = closed(big);
    big.send(new Uint8Array(2 * 1024 * 1024));
    await b;

    const noauth = await open(); // unauthenticated peer sending a valid non-auth frame
    const n = closed(noauth);
    noauth.send(encodeFrame(makeFrame(FrameType.subscribe, { topic: '/drone-1/gps' })));
    await n;

    const before = good.store.totalMessages;
    await until(() => good.store.totalMessages > before + 5, 'healthy client still streaming');
    good.conn.stop();
  });

  it('reconnects and re-subscribes after the connection is lost', async () => {
    const { store, conn } = client(viewer);
    await until(() => (store.buffer('/drone-1/gps')?.total ?? 0) > 0, 'first data');
    const lastSeq = () => store.buffer('/drone-1/gps')?.messages.at(-1)?.sequence ?? 0n;
    const seqBefore = lastSeq();
    // simulate a network drop from the client side by closing its socket underneath it
    (conn as unknown as { ws: SocketLike }).ws.close(4000, 'test drop');
    await until(() => store.status.phase === 'disconnected' || store.status.phase === 'connecting' || store.status.phase === 'authenticating', 'drop noticed');
    await until(() => store.status.phase === 'connected' && lastSeq() > seqBefore + 2n, 'reconnected, re-subscribed and receiving telemetry newer than before the drop');
    conn.stop();
  });
});
