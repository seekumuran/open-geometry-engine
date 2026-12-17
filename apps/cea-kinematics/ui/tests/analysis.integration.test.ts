// End to end: the Intelligence workspace's data path through the real C++ cea-studio-server (policy, ledger, bus, simulators,
// recording service) and the real TypeScript client. Skipped, with a visible reason, when the server binary has not been built.

import { type ChildProcess, spawn } from 'node:child_process';
import { existsSync, mkdtempSync, readdirSync, rmSync, statSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { compareReports } from '../src/lib/analysis';
import { StudioConnection, type SocketLike } from '../src/net/connection';
import { TelemetryStore } from '../src/store/telemetryStore';

const ORIGIN = 'http://localhost:5173';
const ext = process.platform === 'win32' ? '.exe' : '';
const server = process.env['CEA_STUDIO_SERVER'] ?? resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/studio/cea-studio-server' + ext);
const have = existsSync(server);
if (!have) console.warn(`[integration] SKIPPED: need ${server} (build target cea-studio-server)`);

let dir = '';
let proc: ChildProcess | null = null;
let url = '';
let viewer = '';
let operator = '';

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
async function until(cond: () => boolean, what: string, ms = 20000): Promise<void> {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (cond()) return;
    await sleep(25);
  }
  throw new Error(`timed out waiting for ${what}`);
}

const factory = (u: string): SocketLike => new (WebSocket as unknown as new (u: string, o: unknown) => SocketLike)(u, { headers: { Origin: ORIGIN } });
function client(token: string) {
  const store = new TelemetryStore(0);
  const conn = new StudioConnection({ url, token, store, socketFactory: factory, devicePollMs: 100, backoffMs: [100, 400] });
  conn.start();
  return { store, conn };
}

beforeAll(async () => {
  if (!have) return;
  dir = mkdtempSync(join(tmpdir(), 'cea-analysis-it-'));
  const env = { ...process.env };
  delete env['CEA_OGEN_EXE'];
  proc = spawn(server, ['--port', '0', '--geometry-dir', join(dir, 'geometry'), '--recordings-dir', join(dir, 'rec')], { stdio: ['ignore', 'pipe', 'inherit'], env });
  const line = await new Promise<string>((res, rej) => {
    let buf = '';
    proc!.stdout!.on('data', (d: Buffer) => {
      buf += d.toString();
      const i = buf.indexOf('\n');
      if (i >= 0) res(buf.slice(0, i));
    });
    proc!.on('exit', (c) => rej(new Error(`server exited early (${c})`)));
    setTimeout(() => rej(new Error('server did not start')), 20000);
  });
  const info = JSON.parse(line) as { port: number; viewer_token: string; operator_token: string };
  url = `ws://127.0.0.1:${info.port}/`;
  viewer = info.viewer_token;
  operator = info.operator_token;
}, 40000);

afterAll(() => {
  proc?.kill();
  if (dir) rmSync(dir, { recursive: true, force: true });
});

describe.skipIf(!have)('Intelligence end to end', () => {
  it('analyses live telemetry: devices, topics with measured rates, and well-formed anomalies; the stream is unaffected', async () => {
    const { store, conn } = client(operator);
    await until(() => store.status.phase === 'connected', 'connected');
    const first = await conn.analyze('live'); // the first call subscribes
    expect(first.ok, first.text).toBe(true);
    const before = store.buffer('/rover-1/lidar')?.total ?? 0;
    // wait for enough data rather than a fixed time: a loaded (sanitizer) server publishes well below its nominal rate
    let r = await conn.analyze('live');
    for (let i = 0; i < 80 && !((r.report?.topics.find((t) => t.topic === '/rover-1/lidar')?.count ?? 0) >= 4 && (r.report?.messages ?? 0) >= 20); i++) {
      await sleep(250);
      r = await conn.analyze('live');
    }
    expect(r.ok, r.text).toBe(true);
    const rep = r.report!;
    expect(rep.mode).toBe('live');
    expect(rep.source).toBe('studio'); // the caller's tenant
    expect(rep.messages).toBeGreaterThanOrEqual(20);
    expect(rep.devices.map((d) => d.id)).toEqual(expect.arrayContaining(['rover-1', 'drone-1', 'sensor-1']));
    const lidar = rep.topics.find((t) => t.topic === '/rover-1/lidar')!;
    expect(lidar.count).toBeGreaterThanOrEqual(4);
    expect(lidar.mean_hz).toBeGreaterThan(0.5);
    expect(lidar.latency_ms.count).toBeGreaterThan(0);
    expect(rep.channels.find((c) => c.name === 'lidar.points')).toBeDefined();
    expect(rep.channels.find((c) => c.name === 'imu.ax')).toBeDefined();
    for (const a of rep.anomalies) {
      expect(['info', 'warning', 'critical']).toContain(a.severity);
      expect(a.explanation.length).toBeGreaterThan(5);
      expect(a.category).not.toBe('');
    }
    expect(store.buffer('/rover-1/lidar')?.total ?? 0).toBeGreaterThan(before); // analysis ran beside a live stream that kept flowing
    conn.stop();
  });

  it('records a session, analyses it read-only and repeatably, and compares two sessions', async () => {
    const { store, conn } = client(operator);
    await until(() => store.status.phase === 'connected', 'connected');
    await sleep(500);
    const ids: string[] = [];
    for (const seconds of [3.5, 2]) {
      const started = await conn.recordStart('analysis-it');
      expect(started.ok, started.text).toBe(true);
      await sleep(seconds * 1000);
      expect((await conn.recordStop()).ok).toBe(true);
    }
    const listed = await conn.listRecordings();
    ids.push(...listed.sessions.map((s) => s.id));
    expect(ids.length).toBe(2);
    const files = () => readdirSync(join(dir, 'rec')).filter((f) => f.endsWith('.cear')).map((f) => `${f}:${statSync(join(dir, 'rec', f)).size}`).sort();
    const sizes = files();

    const a = await conn.analyze('recording', ids[0]!);
    expect(a.ok, a.text).toBe(true);
    const rep = a.report!;
    const session = listed.sessions.find((s) => s.id === ids[0])!;
    expect(rep.mode).toBe('recording');
    expect(rep.source).toBe(ids[0]);
    expect(rep.recording).toMatchObject({ analysed: true, read_errors: 0, truncated: false, state: 'finalized' });
    expect(rep.recording.messages_read).toBe(session.message_count);
    expect(rep.messages).toBe(session.message_count);
    expect(rep.topics.length).toBeGreaterThanOrEqual(7);
    const again = await conn.analyze('recording', ids[0]!);
    expect(again.report).toEqual(rep); // identical recording, identical analysis
    expect(files()).toEqual(sizes); // the stored data is untouched

    const b = await conn.analyze('recording', ids[1]!);
    expect(b.ok, b.text).toBe(true);
    const rows = compareReports(rep, b.report!);
    expect(rows.find((m) => m.label === 'messages')!.delta).toBe(b.report!.messages - rep.messages);
    expect(rows.length).toBeGreaterThan(10);

    // while this client replays a recording, live analysis still reports live data only
    expect((await conn.openRecording(ids[0]!)).ok).toBe(true);
    const live = await conn.analyze('live');
    expect(live.report?.mode).toBe('live');
    await conn.closeRecording();
    conn.stop();
  }, 60000);

  it('enforces policy and tenant boundaries: a viewer may analyse, names are validated, unknown sessions and kinds are refused', async () => {
    const op = client(operator);
    await until(() => op.store.status.phase === 'connected', 'operator connected');
    await op.conn.recordStart('policy');
    await sleep(1500);
    await op.conn.recordStop();
    const id = (await op.conn.listRecordings()).sessions.at(-1)!.id;
    op.conn.stop();

    const v = client(viewer);
    await until(() => v.store.status.phase === 'connected', 'viewer connected');
    expect((await v.conn.analyze('recording', id)).ok).toBe(true); // recording.read is a viewer permission
    expect((await v.conn.analyze('live')).ok).toBe(true);
    const bad = await v.conn.analyze('recording', '../secret');
    expect(bad.ok).toBe(false);
    expect(bad.report).toBeNull();
    const unknown = await v.conn.analyze('recording', 'rec-does-not-exist');
    expect(unknown.ok).toBe(false);
    expect(unknown.text).not.toBe('');
    v.conn.stop();
  }, 40000);
});
