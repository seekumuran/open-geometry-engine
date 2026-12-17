// End to end: the real TypeScript client stack against the real C++ server, recording to a real directory,
// then restarting the server and replaying the stored session. Waits are event-driven (poll-until with a cap).
// Skipped, with a visible reason, when the server binary has not been built.

import { type ChildProcess, spawn } from 'node:child_process';
import { existsSync, mkdtempSync, readdirSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { StudioConnection, type SocketLike } from '../src/net/connection';
import { TelemetryStore } from '../src/store/telemetryStore';
import type { RecordingSession } from '../src/store/types';

const ORIGIN = 'http://localhost:5173';
const exe =
  process.env['CEA_STUDIO_SERVER'] ??
  resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/studio/cea-studio-server' + (process.platform === 'win32' ? '.exe' : ''));
const have = existsSync(exe);
if (!have) console.warn(`[integration] SKIPPED: server binary not found at ${exe}`);

let dir = '';
let proc: ChildProcess | null = null;
let url = '';
let viewer = '';
let operator = '';

async function until(cond: () => boolean, what: string, ms = 20000): Promise<void> {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (cond()) return;
    await new Promise((r) => setTimeout(r, 25));
  }
  throw new Error(`timed out waiting for ${what}`);
}

async function startServer(): Promise<void> {
  proc = spawn(exe, ['--port', '0', '--recordings-dir', dir], { stdio: ['ignore', 'pipe', 'inherit'] });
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
}

async function stopServer(): Promise<void> {
  const p = proc;
  proc = null;
  if (!p) return;
  const done = new Promise<void>((r) => p.once('exit', () => r()));
  p.kill();
  await done;
}

const factory = (u: string): SocketLike => new (WebSocket as unknown as new (u: string, o: unknown) => SocketLike)(u, { headers: { Origin: ORIGIN } });

function client(token: string) {
  const store = new TelemetryStore(0);
  const conn = new StudioConnection({ url, token, store, socketFactory: factory, devicePollMs: 200, backoffMs: [100, 400] });
  conn.start();
  return { store, conn };
}

beforeAll(async () => {
  if (!have) return;
  dir = mkdtempSync(join(tmpdir(), 'cea-rec-it-'));
  await startServer();
}, 40000);

afterAll(async () => {
  await stopServer();
  if (dir) rmSync(dir, { recursive: true, force: true });
});

describe.skipIf(!have)('recording and playback end to end', () => {
  let sessionId = '';
  let info: RecordingSession;

  it('records live simulator telemetry to disk, and a viewer may not', async () => {
    const op = client(operator);
    const v = client(viewer);
    await until(() => op.store.status.phase === 'connected' && v.store.status.phase === 'connected' && (op.store.buffer('/drone-1/gps')?.total ?? 0) > 2, 'live data');
    expect((await v.conn.recordStart('viewer attempt')).ok).toBe(false); // recording.manage is operator-only
    const started = await op.conn.recordStart('integration run');
    expect(started.ok, started.text).toBe(true);
    sessionId = started.text;
    expect(sessionId).toMatch(/^rec-\d{8}-\d{6}-\d{3}$/);
    await until(() => op.store.server?.recording.state === 'recording' && (op.store.server?.recording.messages ?? 0) > 20, 'recorder running');
    await until(() => v.store.server?.recording.state === 'recording', 'every client sees that a recording is running');
    expect((await op.conn.recordStart('second')).ok).toBe(false); // one at a time
    await new Promise((r) => setTimeout(r, 1500)); // record a little more, in real time
    const stopped = await op.conn.recordStop();
    expect(stopped.ok, stopped.text).toBe(true);
    await until(() => op.store.server?.recording.state === 'idle', 'idle after stop');
    expect(op.store.server!.recording.dropped).toBe(0);
    const list = await v.conn.listRecordings();
    expect(list.ok, list.text).toBe(true);
    const found = list.sessions.find((s) => s.id === sessionId)!;
    expect(found).toBeDefined();
    info = found;
    expect(info.state).toBe('finalized');
    expect(info.label).toBe('integration run');
    expect(info.message_count).toBeGreaterThan(20);
    expect(info.topics.map((t) => t.topic).sort()).toEqual(['/drone-1/gps', '/drone-1/imu', '/drone-1/status', '/rover-1/lidar', '/rover-1/status', '/sensor-1/sensor', '/sensor-1/status']);
    expect(readdirSync(dir).filter((f) => f.endsWith('.cear'))).toEqual([`${sessionId}.cear`]); // a real file on disk
    op.conn.stop();
    v.conn.stop();
  }, 60000);

  it('replays the stored session through the same data path, isolated from live telemetry', async () => {
    const v = client(viewer);
    await until(() => v.store.status.phase === 'connected' && (v.store.buffer('/drone-1/gps')?.total ?? 0) > 0, 'live data first');
    expect(v.store.inPlayback).toBe(false);
    const opened = await v.conn.openRecording(sessionId);
    expect(opened.ok).toBe(true);
    await until(() => v.store.inPlayback && v.store.server?.playback?.state === 'stopped', 'playback mode');
    // everything on screen now comes from the recording: tagged recorded, with the recorded origin kept
    await until(() => v.store.topicNames().length >= 1, 'start snapshot'); // only topics that have spoken by the first instant
    for (const t of v.store.topicNames()) {
      const m = v.store.at(t, null)!;
      expect(m.metadata['source']).toBe('recorded');
      expect(m.metadata['origin_source']).toBe('simulated');
      expect(m.metadata['recording']).toBe(sessionId);
    }
    // seek to the middle: a new epoch, a clean slate, and the state at that time (never newer than the cursor)
    const pb = v.store.server!.playback!;
    const mid = BigInt(pb.start_ns) + (BigInt(pb.end_ns) - BigInt(pb.start_ns)) / 2n;
    const epochBefore = pb.epoch;
    expect((await v.conn.playback('seek', { ns: mid.toString() })).ok).toBe(true);
    await until(() => (v.store.server?.playback?.epoch ?? 0) > epochBefore && v.store.topicNames().length >= 3, 'snapshot after seek');
    for (const t of v.store.topicNames()) for (const m of v.store.buffer(t)!.messages) expect(m.receiveNs).toBeLessThanOrEqual(mid);
    // play from the start at 16x to the end: every recorded message of a topic arrives exactly once
    const stop = await v.conn.playback('stop');
    expect(stop.ok, stop.text).toBe(true);
    await until(() => v.store.server?.playback?.state === 'stopped' && v.store.topicNames().length >= 1, 'stopped at the start');
    expect((await v.conn.playback('speed', { x: '16' })).ok).toBe(true);
    expect((await v.conn.playback('play')).ok).toBe(true);
    await until(() => v.store.server?.playback?.state === 'ended', 'end of recording');
    const gps = info.topics.find((t) => t.topic === '/drone-1/gps')!.count;
    await until(() => (v.store.buffer('/drone-1/gps')?.total ?? 0) === gps, `all ${gps} gps messages replayed`);
    const seqs = v.store.buffer('/drone-1/gps')!.messages.map((m) => m.sequence);
    expect(seqs.every((s, i) => i === 0 || s > seqs[i - 1]!)).toBe(true); // recorded order
    // after the end, nothing live leaks in
    await new Promise((r) => setTimeout(r, 400));
    for (const t of v.store.topicNames()) expect(v.store.buffer(t)!.messages.every((m) => m.metadata['source'] === 'recorded')).toBe(true);
    expect(v.store.malformed).toBe(0);
    // step through messages from the beginning
    expect((await v.conn.playback('begin')).ok).toBe(true);
    await until(() => v.store.server?.playback?.state !== 'ended' && v.store.server?.playback?.position_ns === pb.start_ns, 'at the beginning');
    const p0 = BigInt(v.store.server!.playback!.position_ns);
    expect((await v.conn.playback('step', { dir: '1' })).ok).toBe(true);
    await until(() => BigInt(v.store.server!.playback!.position_ns) > p0, 'one step forward');
    // back to live: replayed data is gone and live data resumes
    expect((await v.conn.closeRecording()).ok).toBe(true);
    await until(() => !v.store.inPlayback, 'live mode');
    await until(() => (v.store.buffer('/drone-1/gps')?.total ?? 0) > 2, 'live data again');
    for (const t of v.store.topicNames()) expect(v.store.at(t, null)!.metadata['source']).toBe('simulated');
    v.conn.stop();
  }, 90000);

  it('survives a server restart: the session is listed and replays from the files on disk', async () => {
    await stopServer();
    await startServer();
    const op = client(operator);
    await until(() => op.store.status.phase === 'connected', 'reconnected to the restarted server');
    const list = await op.conn.listRecordings();
    const again = list.sessions.find((s) => s.id === sessionId)!;
    expect(again).toBeDefined();
    expect(again.message_count).toBe(info.message_count);
    expect(again.state).toBe('finalized');
    expect((await op.conn.openRecording(sessionId)).ok).toBe(true);
    await until(() => op.store.inPlayback && op.store.topicNames().length >= 1, 'replay after restart');
    expect((await op.conn.playback('end')).ok).toBe(true);
    await until(() => op.store.server?.playback?.state === 'ended', 'seek to the end');
    // The server pushes the new epoch's `state` frame first (so the client drops stale data) and the snapshot frames after it: wait for the data itself.
    await until(() => (op.store.buffer('/drone-1/gps')?.messages.length ?? 0) > 0, 'the snapshot at the end of the recording');
    op.conn.stop();
  }, 60000);

  it('refuses malformed session ids and playback commands without side effects', async () => {
    const op = client(operator);
    await until(() => op.store.status.phase === 'connected', 'connected');
    for (const bad of ['../../etc/passwd', '..\\..\\x', 'A', '', 'does-not-exist', 'a/b']) expect((await op.conn.openRecording(bad)).ok, bad).toBe(false);
    expect((await op.conn.playback('play')).ok).toBe(false); // not in playback
    expect((await op.conn.recordStop()).ok).toBe(false); // nothing recording
    expect(op.store.inPlayback).toBe(false);
    expect((await op.conn.openRecording(sessionId)).ok).toBe(true);
    for (const [cmd, args] of [['seek', { ns: 'abc' }], ['seek', {}], ['speed', { x: '3' }], ['step', { dir: '9' }], ['teleport', {}]] as const)
      expect((await op.conn.playback(cmd, { ...args })).ok, cmd).toBe(false);
    await until(() => op.store.inPlayback, 'playback state');
    expect(op.store.server?.playback?.error).toBe('');
    op.conn.stop();
  }, 60000);
});
