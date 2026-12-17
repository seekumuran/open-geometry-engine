#!/usr/bin/env node
// Diagnostic harness for the "Release WebSocket request stall" (M9; see docs/DEPLOYMENT.md section 9).
//
// It starts a cea-studio-server, connects N clients, authenticates and subscribes them to topics, then sends one `list_recordings` request per client
// every --period ms for --secs seconds, and reports how many requests were slow or never answered. Exit status 0 only if every request was answered
// within --slow-ms. With --proxy every client's traffic goes through a logging TCP proxy, which shows whether request bytes reached the server's
// socket (`P c2s ... flushed`) even when the server's callback never saw them. --dump FILE writes the merged client/proxy/server timeline whenever a
// request was slow or lost; it includes any `D ...` diagnostic lines the server prints on stderr (only an instrumented server prints those).
//
//   node software/scripts/ws_stall_harness.mjs --server <path>/cea-studio-server.exe [--clients 2] [--secs 15] [--period 100]
//        [--subs all|none|/topic,/topic] [--extra-drones N] [--proxy] [--slow-ms 2000] [--dump timeline.txt]
//
// Needs Node.js 22.6+ (it imports the UI's TypeScript frame codec directly; Node 24 does this by default) and no npm packages: it uses Node's
// built-in WebSocket. Use a RELEASE-built server: the stall never showed on the (slower) sanitizer build. Tokens are never printed.

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { parseArgs } from 'node:util';
import { decodeFrame, encodeFrame, FrameType, makeFrame } from '../ui/src/protocol/frame.ts';

const { values: a } = parseArgs({
  options: {
    server: { type: 'string', default: process.env.CEA_STUDIO_SERVER },
    clients: { type: 'string', default: '2' },
    secs: { type: 'string', default: '15' },
    period: { type: 'string', default: '100' },
    subs: { type: 'string', default: 'all' },
    'extra-drones': { type: 'string', default: '0' },
    'slow-ms': { type: 'string', default: '2000' },
    proxy: { type: 'boolean', default: false },
    dump: { type: 'string' },
  },
});
if (!a.server || !fs.existsSync(a.server)) {
  console.error('ws_stall_harness: --server <cea-studio-server executable> (or env CEA_STUDIO_SERVER) is required');
  process.exit(2);
}
const CLIENTS = Number(a.clients), SECS = Number(a.secs), PERIOD = Number(a.period), SLOW = Number(a['slow-ms']), EXTRA = Number(a['extra-drones']);
const ALL = ['/drone-1/gps', '/drone-1/imu', '/drone-1/status', '/rover-1/lidar', '/rover-1/status', '/sensor-1/sensor', '/sensor-1/status'];
const SUBS = a.subs === 'none' ? [] : a.subs === 'all' ? ALL : a.subs.split(',');
const REQUEST_TIMEOUT_MS = 5000;

const t0 = performance.now();
const now = () => performance.now() - t0;
const timeline = [];
const note = (s) => timeline.push(`${now().toFixed(1).padStart(9)} ${s}`);

const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'cea-ws-stall-'));
const proc = spawn(a.server, ['--port', '0', '--recordings-dir', path.join(dataDir, 'rec'), '--geometry-dir', path.join(dataDir, 'geo')], { stdio: ['ignore', 'pipe', 'pipe'] });
proc.stderr.on('data', (d) => { for (const l of d.toString().split('\n')) if (l.startsWith('D ')) note('S ' + l.slice(2)); });
let proxyServer = null;
let exitCode = 0;
const cleanup = () => {
  for (const c of clients) { try { c.ws.close(); } catch { /* already closed */ } }
  try { proxyServer?.close(); } catch { /* ignore */ }
  proc.kill();
  fs.rmSync(dataDir, { recursive: true, force: true });
};

const clients = [];
try {
  let buf = '';
  const line = await new Promise((resolve, reject) => {
    proc.stdout.on('data', (d) => { buf += d; const i = buf.indexOf('\n'); if (i >= 0) resolve(buf.slice(0, i)); });
    proc.on('exit', (c) => reject(new Error(`server exited early (${c})`)));
    setTimeout(() => reject(new Error('server did not report listening within 20 s')), 20000);
  });
  const info = JSON.parse(line);
  let port = info.port;
  if (a.proxy) {
    proxyServer = net.createServer((c) => {
      const up = net.connect(info.port, '127.0.0.1');
      c.setNoDelay(true); up.setNoDelay(true);
      c.on('data', (d) => { note(`P c2s ${d.length}B`); up.write(d, () => note(`P c2s ${d.length}B flushed to server socket`)); });
      up.on('data', (d) => { if (d.length < 400) note(`P s2c ${d.length}B`); c.write(d); });
      c.on('close', () => up.destroy()); up.on('close', () => c.destroy()); c.on('error', () => {}); up.on('error', () => {});
    });
    await new Promise((r) => proxyServer.listen(0, '127.0.0.1', r));
    port = proxyServer.address().port;
  }

  const results = [];
  for (let ci = 0; ci < CLIENTS; ci++) {
    const ws = new WebSocket(`ws://127.0.0.1:${port}/`, { headers: { Origin: 'http://localhost:5173' } });
    ws.binaryType = 'arraybuffer';
    const c = { ci, ws, pending: new Map(), next: 1n, data: 0 };
    ws.onmessage = (ev) => {
      const f = decodeFrame(new Uint8Array(ev.data));
      if (!f) return;
      if (f.type === FrameType.data) { c.data++; return; }
      const done = c.pending.get(f.requestId);
      if (done) { c.pending.delete(f.requestId); note(`C${ci} reply req=${f.requestId} type=${f.type}`); done(); }
    };
    await new Promise((resolve, reject) => { ws.onopen = resolve; ws.onerror = () => reject(new Error(`client ${ci}: connection failed`)); });
    c.rpc = (frame, label) => new Promise((resolve) => {
      const id = c.next++, start = now();
      note(`C${ci} create req=${id} ${label}`);
      const timer = setTimeout(() => { c.pending.delete(id); note(`C${ci} TIMEOUT req=${id} ${label}`); results.push({ ci, id, label, ms: -1, start }); resolve(-1); }, REQUEST_TIMEOUT_MS);
      c.pending.set(id, () => { clearTimeout(timer); const ms = now() - start; results.push({ ci, id, label, ms, start }); resolve(ms); });
      ws.send(encodeFrame({ ...frame, requestId: id }));
      note(`C${ci} submitted req=${id}`);
    });
    clients.push(c);
  }
  for (const c of clients) await c.rpc(makeFrame(FrameType.auth, { text: info.operator_token }), 'auth');
  const subs = [...SUBS];
  for (let i = 0; i < EXTRA; i++) {
    await clients[0].rpc(makeFrame(FrameType.createDevice, { topic: `x-${i}`, text: 'quadcopter' }), 'create-device');
    subs.push(`/x-${i}/gps`, `/x-${i}/imu`);
  }
  for (const c of clients) for (const topic of subs) await c.rpc(makeFrame(FrameType.subscribe, { topic }), 'subscribe');

  results.length = 0;
  const end = now() + SECS * 1000;
  await Promise.all(clients.map(async (c) => {
    while (now() < end) {
      await c.rpc(makeFrame(FrameType.listRecordings), 'list_recordings');
      await new Promise((r) => setTimeout(r, PERIOD));
    }
  }));

  const lost = results.filter((r) => r.ms < 0);
  const slow = results.filter((r) => r.ms >= SLOW);
  const worst = Math.max(0, ...results.filter((r) => r.ms >= 0).map((r) => r.ms));
  console.log(`clients=${CLIENTS} subs=${subs.length} period=${PERIOD}ms secs=${SECS} proxy=${a.proxy ? 'yes' : 'no'}: requests=${results.length} unanswered=${lost.length} slower_than_${SLOW}ms=${slow.length} worst=${worst.toFixed(1)}ms data_frames_per_client=${clients.map((c) => c.data).join('/')}`);
  for (const r of [...lost, ...slow].slice(0, 10)) console.log(`  client ${r.ci} request ${r.id} (${r.label}) at +${r.start.toFixed(0)} ms: ${r.ms < 0 ? `no reply within ${REQUEST_TIMEOUT_MS} ms` : `${r.ms.toFixed(0)} ms`}`);
  if (lost.length || slow.length) {
    exitCode = 1;
    if (a.dump) { fs.writeFileSync(a.dump, timeline.join('\n')); console.log(`  timeline written to ${a.dump}`); }
  }
} catch (e) {
  console.error('ws_stall_harness:', e.message);
  exitCode = 2;
} finally {
  cleanup();
}
process.exit(exitCode);
