// Regression test for the Windows request stall found in M9 (docs/DEPLOYMENT.md section 9).
//
// Symptom: against a RELEASE-built cea-studio-server, with two or more clients streaming the default fleet, a client's request intermittently got no
// reply for 5 s or more: IXWebSocket's per-connection read thread (Windows) stayed blocked while the request bytes sat unread on its socket.
// Cause: IXWebSocket made server-side sends blocking, which made our sender thread run a second poll on the connection's socket. The fix is the
// one-line patch applied to the pinned IXWebSocket source (cmake/patch_ixwebsocket.cmake).
//
// THIS TEST ONLY MEANS SOMETHING AGAINST A RELEASE BUILD. The sanitizer build publishes about 3x slower and never showed the stall, so the test
// passes there with or without the patch. Run it as:
//     CEA_STUDIO_SERVER=<path to a Release cea-studio-server> npx vitest run --project integration tests/ws-request-latency.integration.test.ts
// (the packaged server, <prefix>/bin/cea-studio-server.exe, is the intended target). A warning is printed when the server is not a Release build.
//
// What it does: two clients, both authenticated and subscribed to all seven default topics, each sending `list_recordings` every 100 ms for 15 s.
// It fails if any request is unanswered after 5 s or any reply takes longer than 2 s, and says which request, when, and what the server printed.

import { type ChildProcess, spawn, spawnSync } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { afterAll, describe, expect, it } from 'vitest';
import { decodeFrame, encodeFrame, FrameType, makeFrame, type Frame } from '../src/protocol/frame';

const ext = process.platform === 'win32' ? '.exe' : '';
const server = process.env['CEA_STUDIO_SERVER'] ?? resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/studio/cea-studio-server' + ext);
const have = existsSync(server);
if (!have) console.warn(`[integration] SKIPPED: need ${server} (build target cea-studio-server)`);

const TOPICS = ['/drone-1/gps', '/drone-1/imu', '/drone-1/status', '/rover-1/lidar', '/rover-1/status', '/sensor-1/sensor', '/sensor-1/status'];
const CLIENTS = 2;
const STREAM_SECONDS = 15;
const PERIOD_MS = 100;
const REQUEST_TIMEOUT_MS = 5000;
const MAX_REPLY_MS = 2000;

let proc: ChildProcess | null = null;
let dir = '';
afterAll(() => {
  proc?.kill();
  if (dir) rmSync(dir, { recursive: true, force: true });
});

interface Sample { client: number; id: bigint; label: string; startMs: number; ms: number } // ms < 0: no reply within REQUEST_TIMEOUT_MS

describe.skipIf(!have)('request latency while the default fleet streams (Release server)', () => {
  it(`answers every request of ${CLIENTS} streaming clients within ${MAX_REPLY_MS} ms for ${STREAM_SECONDS} s`, async () => {
    const version = spawnSync(server, ['--version'], { encoding: 'utf-8' }).stdout.trim();
    if (!/\(Release\)/.test(version)) console.warn(`[ws-request-latency] WARNING: ${server} reports "${version}", not a Release build: this test cannot show the stall there (see the header of this file)`);

    dir = mkdtempSync(join(tmpdir(), 'cea-latency-it-'));
    proc = spawn(server, ['--port', '0', '--recordings-dir', join(dir, 'rec'), '--geometry-dir', join(dir, 'geo')], { stdio: ['ignore', 'pipe', 'pipe'] });
    const serverStderr: string[] = [];
    proc.stderr!.on('data', (d: Buffer) => serverStderr.push(...d.toString().split('\n').filter((l) => l !== '')));
    let buf = '';
    const first = await new Promise<string>((res, rej) => {
      proc!.stdout!.on('data', (d: Buffer) => {
        buf += d.toString();
        const i = buf.indexOf('\n');
        if (i >= 0) res(buf.slice(0, i));
      });
      proc!.on('exit', (c) => rej(new Error(`server exited early (${c}); stderr: ${serverStderr.slice(-5).join(' | ')}`)));
      setTimeout(() => rej(new Error('server did not report listening within 20 s')), 20000);
    });
    const info = JSON.parse(first) as { port: number; operator_token: string }; // the token is never printed by this test

    const t0 = performance.now();
    const clock = () => performance.now() - t0;
    const samples: Sample[] = [];
    const sockets: WebSocket[] = [];
    const dataFrames: number[] = [];
    const rpcs: ((f: Frame, label: string) => Promise<number>)[] = [];
    try {
      for (let ci = 0; ci < CLIENTS; ci++) {
        const ws = new (WebSocket as unknown as new (u: string, o: unknown) => WebSocket)(`ws://127.0.0.1:${info.port}/`, { headers: { Origin: 'http://localhost:5173' } });
        ws.binaryType = 'arraybuffer';
        sockets.push(ws);
        dataFrames.push(0);
        const pending = new Map<bigint, () => void>();
        ws.onmessage = (ev) => {
          const f = decodeFrame(new Uint8Array(ev.data as ArrayBuffer));
          if (!f) return;
          if (f.type === FrameType.data) { dataFrames[ci]!++; return; }
          const done = pending.get(f.requestId);
          if (done) { pending.delete(f.requestId); done(); }
        };
        await new Promise<void>((res, rej) => { ws.onopen = () => res(); ws.onerror = () => rej(new Error(`client ${ci}: connection failed`)); });
        let next = 1n;
        rpcs.push(
          (frame, label) =>
            new Promise<number>((res) => {
              const id = next++;
              const startMs = clock();
              const timer = setTimeout(() => { pending.delete(id); samples.push({ client: ci, id, label, startMs, ms: -1 }); res(-1); }, REQUEST_TIMEOUT_MS);
              pending.set(id, () => { clearTimeout(timer); const ms = clock() - startMs; samples.push({ client: ci, id, label, startMs, ms }); res(ms); });
              ws.send(encodeFrame({ ...frame, requestId: id }));
            }),
        );
      }
      for (const rpc of rpcs) expect(await rpc(makeFrame(FrameType.auth, { text: info.operator_token }), 'auth')).toBeGreaterThanOrEqual(0);
      for (const rpc of rpcs) for (const topic of TOPICS) expect(await rpc(makeFrame(FrameType.subscribe, { topic }), 'subscribe'), `subscribe ${topic}`).toBeGreaterThanOrEqual(0);

      samples.length = 0;
      const end = clock() + STREAM_SECONDS * 1000;
      await Promise.all(rpcs.map(async (rpc) => { while (clock() < end) { await rpc(makeFrame(FrameType.listRecordings), 'list_recordings'); await new Promise((r) => setTimeout(r, PERIOD_MS)); } }));

      const unanswered = samples.filter((s) => s.ms < 0);
      const slow = samples.filter((s) => s.ms >= MAX_REPLY_MS);
      const worst = Math.max(0, ...samples.filter((s) => s.ms >= 0).map((s) => s.ms));
      const detail = (s: Sample) => `client ${s.client} request ${s.id} at +${s.startMs.toFixed(0)} ms: ${s.ms < 0 ? `no reply within ${REQUEST_TIMEOUT_MS} ms` : `${s.ms.toFixed(0)} ms`}`;
      expect(
        unanswered.length + slow.length,
        [
          `${unanswered.length} unanswered and ${slow.length} slow (> ${MAX_REPLY_MS} ms) of ${samples.length} requests; worst answered ${worst.toFixed(0)} ms; telemetry frames received per client: ${dataFrames.join(', ')}.`,
          ...[...unanswered, ...slow].slice(0, 8).map(detail),
          'This is the IXWebSocket Windows read-thread stall: check that the pinned IXWebSocket was patched (cmake/patch_ixwebsocket.cmake; a configured build prints',
          '"patch_ixwebsocket: ... -> _blockingSend = false") and run scripts/ws_stall_harness.mjs --proxy --dump <file> against this server for a timeline.',
          `server stderr (last ${Math.min(10, serverStderr.length)} lines): ${serverStderr.slice(-10).join(' | ') || '(none)'}`,
        ].join('\n'),
      ).toBe(0);
      expect(samples.length).toBeGreaterThan(CLIENTS * (STREAM_SECONDS * 1000) / (PERIOD_MS + 50)); // the clients really sent requests the whole time
      expect(Math.min(...dataFrames)).toBeGreaterThan(STREAM_SECONDS * 5); // and the server really streamed to both
    } finally {
      for (const ws of sockets) { try { ws.close(); } catch { /* already closed */ } }
      proc?.kill();
      proc = null;
      rmSync(dir, { recursive: true, force: true });
      dir = '';
    }
  }, 90000);
});
