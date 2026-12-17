// End to end: geometry imported with the real `cea-geometry` tool, served by the real C++ cea-studio-server (policy, ledger, bus, simulators),
// consumed by the real TypeScript client stack. OGEN itself is NOT involved here (it is optional; see the C++ OgenReal test for that).
// Skipped, with a visible reason, when either binary has not been built.

import { type ChildProcess, spawn, spawnSync } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { decodePointCloud } from '../src/lib/pointcloud';
import { decodeTriangleMesh } from '../src/lib/mesh';
import { StudioConnection, type SocketLike } from '../src/net/connection';
import { TelemetryStore } from '../src/store/telemetryStore';

const ORIGIN = 'http://localhost:5173';
const ext = process.platform === 'win32' ? '.exe' : '';
const server = process.env['CEA_STUDIO_SERVER'] ?? resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/studio/cea-studio-server' + ext);
const tool = process.env['CEA_GEOMETRY_TOOL'] ?? resolve(__dirname, '../../../build/CEA-Kinematics-SWE/src/geometry/cea-geometry' + ext);
const have = existsSync(server) && existsSync(tool);
if (!have) console.warn(`[integration] SKIPPED: need ${server} and ${tool} (build targets cea-studio-server, cea-geometry)`);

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

const factory = (u: string): SocketLike => new (WebSocket as unknown as new (u: string, o: unknown) => SocketLike)(u, { headers: { Origin: ORIGIN } });

function client(token: string) {
  const store = new TelemetryStore(0);
  const conn = new StudioConnection({ url, token, store, socketFactory: factory, devicePollMs: 100, backoffMs: [100, 400] });
  conn.start();
  return { store, conn };
}

/** A binary STL of an axis-aligned box (12 triangles). */
function boxStl(x0: number, y0: number, z0: number, x1: number, y1: number, z1: number): Buffer {
  const p = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
  const tri = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
  const b = Buffer.alloc(84 + 50 * tri.length);
  b.writeUInt32LE(tri.length, 80);
  tri.forEach((t, i) => {
    t.forEach((v, k) => p[v]!.forEach((c, a) => b.writeFloatLE(c, 84 + 50 * i + 12 + 12 * k + 4 * a)));
  });
  return b;
}

beforeAll(async () => {
  if (!have) return;
  dir = mkdtempSync(join(tmpdir(), 'cea-geometry-it-'));
  writeFileSync(join(dir, 'wall.stl'), boxStl(10, -2, 0, 10.5, 2, 3));
  const geo = join(dir, 'geometry');
  const imp = (extra: string[]) => spawnSync(tool, ['import', join(dir, 'wall.stl'), '--geometry-dir', geo, '--tenant', 'studio', '--name', 'wall', ...extra], { encoding: 'utf-8' });
  // the tool refuses to guess: no frame, no import
  const refused = imp(['--unit', 'm']);
  expect(refused.status).toBe(2);
  expect(refused.stderr).toMatch(/--frame/);
  const ok = imp(['--unit', 'm', '--frame', 'z-up']);
  expect(ok.status, ok.stderr).toBe(0);
  expect(ok.stdout).toMatch(/imported studio\/wall/);
  const env = { ...process.env };
  delete env['CEA_OGEN_EXE']; // OGEN stays unconfigured: the Studio must say so and everything else must work
  proc = spawn(server, ['--port', '0', '--geometry-dir', geo, '--recordings-dir', join(dir, 'rec')], { stdio: ['ignore', 'pipe', 'inherit'], env });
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

describe.skipIf(!have)('imported geometry end to end', () => {
  it('lists the imported geometry and says OGEN is not configured (it is optional)', async () => {
    const { conn } = client(operator);
    let listing = null as Awaited<ReturnType<typeof conn.listGeometry>>;
    for (let i = 0; i < 100 && listing === null; i++) {
      listing = await conn.listGeometry();
      if (listing === null) await new Promise((r) => setTimeout(r, 100));
    }
    expect(listing).not.toBeNull();
    expect(listing!.meshes.map((m) => m.name)).toEqual(['wall']);
    expect(listing!.meshes[0]).toMatchObject({ origin: 'external-stl', unit: 'm', frame: 'z-up' });
    expect(listing!.meshes[0]!.hash).toMatch(/^[0-9a-f]{64}$/);
    expect(listing!.ogen.state).toBe('not-configured');
    conn.stop();
  });

  it('a device created with the geometry streams the mesh, its LiDAR sees the wall, and the client decodes both', async () => {
    const { store, conn } = client(operator);
    await until(() => store.status.phase === 'connected', 'connected');
    const listing = (await conn.listGeometry())!;
    const made = await conn.createDevice('rover-m', 'rover', { environment: 'empty', 'environment.mesh': 'wall', 'lidar.rings': '1', 'lidar.h_res_deg': '90', 'lidar.v_min_deg': '0', 'lidar.v_max_deg': '0', 'lidar.range_noise_m': '0' });
    expect(made).toEqual({ ok: true, message: 'created' });
    await until(() => store.buffer('/rover-m/environment') !== undefined && store.buffer('/rover-m/lidar') !== undefined, 'mesh and lidar topics');
    const mesh = decodeTriangleMesh(store.at('/rover-m/environment', null)!);
    expect(mesh).not.toBeNull();
    expect(mesh!.triangles).toBe(12);
    expect(mesh!.key).toBe(listing.meshes[0]!.hash); // the hash on the wire is the hash in the manifest
    expect(mesh!.name).toBe('wall');
    const cloud = decodePointCloud(store.at('/rover-m/lidar', null)!)!;
    let nearest = Infinity;
    for (let i = 0; i < cloud.xyz.length; i += 3) nearest = Math.min(nearest, Math.abs((cloud.xyz[i] as number) - 10));
    expect(nearest).toBeLessThan(1e-3); // a LiDAR return exactly on the imported wall's face, 10 m ahead
    // removing and re-creating the device: the same client receives the mesh again (re-subscription after removal)
    expect(await conn.removeDevice('rover-m')).toEqual({ ok: true, message: 'removed' });
    await until(() => store.buffer('/rover-m/environment') === undefined, 'stale telemetry pruned');
    expect((await conn.createDevice('rover-m', 'rover', { environment: 'empty', 'environment.mesh': 'wall' })).ok).toBe(true);
    await until(() => store.buffer('/rover-m/environment') !== undefined, 'mesh after re-creation');
    conn.stop();
  });

  it('refuses names that are not bare geometry names, and a viewer may list but not load', async () => {
    const op = client(operator);
    await until(() => op.store.status.phase === 'connected', 'operator connected');
    for (const bad of ['../wall', 'a/b', 'wall.stl', 'missing']) {
      const r = await op.conn.createDevice('rover-x', 'rover', { 'environment.mesh': bad });
      expect(r.ok, bad).toBe(false);
      expect(r.message, bad).toMatch(/environment\.mesh/);
    }
    expect(op.store.devices.some((d) => d.id === 'rover-x')).toBe(false);
    op.conn.stop();
    const v = client(viewer);
    await until(() => v.store.status.phase === 'connected', 'viewer connected');
    expect((await v.conn.listGeometry())!.meshes).toHaveLength(1);
    const denied = await v.conn.createDevice('rover-v', 'rover', { 'environment.mesh': 'wall' });
    expect(denied.ok).toBe(false);
    v.conn.stop();
  });
});
