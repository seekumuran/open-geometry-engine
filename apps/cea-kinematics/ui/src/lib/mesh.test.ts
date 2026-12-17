import { describe, expect, it } from 'vitest';
import { decodeTriangleMesh, MAX_MESH_TRIANGLES, poseFromStatus, transformPoint, worldToSensor } from './mesh';
import { msg, poseStatus, triangleMesh } from '../test/fixtures';

describe('decodeTriangleMesh', () => {
  it('decodes exactly what the server publishes', () => {
    const m = decodeTriangleMesh(triangleMesh('rover-1', 'b'.repeat(64), 'wall'))!;
    expect(m.key).toBe('b'.repeat(64));
    expect(m.name).toBe('wall');
    expect(m.triangles).toBe(2);
    expect(m.vertices).toBe(4);
    expect(Array.from(m.positions.slice(0, 6))).toEqual([10, -2, 0, 10, 2, 0]);
    expect(Array.from(m.indices)).toEqual([0, 1, 2, 0, 2, 3]);
  });

  it('copes with a blob that is not 4-byte aligned in its backing buffer', () => {
    const good = triangleMesh();
    const backing = new Uint8Array(good.blob!.length + 3);
    backing.set(good.blob!, 3);
    const shifted = { ...good, blob: backing.subarray(3) };
    expect(decodeTriangleMesh(shifted)!.indices[5]).toBe(3);
  });

  it('refuses everything that is not a well-formed mesh', () => {
    const good = triangleMesh();
    const bad = (patch: Partial<typeof good>) => decodeTriangleMesh({ ...good, ...patch });
    expect(bad({ schema: 'PointCloud' })).toBeNull();
    expect(bad({ frameId: 'wgs84' })).toBeNull();
    expect(bad({ blob: null })).toBeNull();
    expect(bad({ blob: good.blob!.slice(0, good.blob!.length - 4) })).toBeNull(); // wrong size
    expect(bad({ blob: new Uint8Array(good.blob!.length + 4) })).toBeNull();
    expect(bad({ fields: { ...good.fields, vertex_count: 9 } })).toBeNull();
    expect(bad({ fields: { ...good.fields, triangle_count: 0 } })).toBeNull();
    expect(bad({ fields: { ...good.fields, triangle_count: MAX_MESH_TRIANGLES + 1 } })).toBeNull();
    expect(bad({ fields: { ...good.fields, vertex_count: 2.5 } })).toBeNull();
    expect(bad({ fields: { ...good.fields, content_hash: 'short' } })).toBeNull();
    expect(bad({ fields: { ...good.fields, content_hash: 7 } })).toBeNull();
    const nan = good.blob!.slice();
    new DataView(nan.buffer).setFloat32(4, NaN, true);
    expect(bad({ blob: nan })).toBeNull(); // a non-finite coordinate
    const wild = good.blob!.slice();
    new DataView(wild.buffer).setUint32(4 * 12 + 8, 99, true);
    expect(bad({ blob: wild })).toBeNull(); // an index outside the vertex array
    expect(decodeTriangleMesh(msg({ topic: '/x', schema: 'TriangleMesh' }))).toBeNull();
  });

  it('accepts counts as bigint (the wire decoder produces them for large values)', () => {
    const good = triangleMesh();
    expect(decodeTriangleMesh({ ...good, fields: { ...good.fields, vertex_count: 4n, triangle_count: 2n } })).not.toBeNull();
  });
});

describe('worldToSensor', () => {
  const near = (a: number[], b: number[]) => a.forEach((v, i) => expect(v).toBeCloseTo(b[i] as number, 9));

  it('is the identity plus the mount height for a rover at the origin facing +x', () => {
    const m = worldToSensor({ x: 0, y: 0, yaw: 0 }, 1.8);
    near(transformPoint(m, [10, 2, 0]), [10, 2, -1.8]); // a wall point appears ahead, and the ground (z = 0) is 1.8 m below the sensor
    near(transformPoint(m, [0, 0, 1.8]), [0, 0, 0]);
  });

  it('puts the rover at the sensor origin wherever it is', () => {
    const m = worldToSensor({ x: 5, y: 2, yaw: 0.7 }, 1.8);
    near(transformPoint(m, [5, 2, 1.8]), [0, 0, 0]);
  });

  it('rotates with the heading: a point straight ahead of the rover is on its +x axis', () => {
    const m = worldToSensor({ x: 5, y: 2, yaw: Math.PI / 2 }, 1.8); // facing north
    near(transformPoint(m, [5, 12, 1.8]), [10, 0, 0]); // 10 m north of the rover is 10 m forward
    near(transformPoint(m, [-5, 2, 1.8]), [0, 10, 0]); // 10 m west is 10 m to its left
  });

  it('is the inverse of the transform the simulator applies when it casts rays', () => {
    // The simulator makes a world ray direction from a sensor-frame one as (lx cos - ly sin, lx sin + ly cos); a hit at range r is
    // origin + r * world_dir, and the cloud stores r * local_dir. The mesh must therefore map back onto that local point.
    const pose = { x: -3, y: 4, yaw: 1.1 };
    const lx = 0.6;
    const ly = 0.8;
    const lz = 0;
    const r = 7;
    const wx = lx * Math.cos(pose.yaw) - ly * Math.sin(pose.yaw);
    const wy = lx * Math.sin(pose.yaw) + ly * Math.cos(pose.yaw);
    const hit: [number, number, number] = [pose.x + r * wx, pose.y + r * wy, 1.8 + r * lz];
    near(transformPoint(worldToSensor(pose, 1.8), hit), [r * lx, r * ly, r * lz]);
  });

  it('assumes the origin when no pose is known, and reads a pose only from numbers', () => {
    near(transformPoint(worldToSensor(null, 1.8), [1, 2, 3]), [1, 2, 1.2]);
    expect(poseFromStatus(undefined)).toBeNull();
    expect(poseFromStatus(poseStatus('r', 1, 2, 3))).toEqual({ x: 1, y: 2, yaw: 3 });
    expect(poseFromStatus(msg({ topic: '/r/status', schema: 'Generic', fields: { x_m: 'a', y_m: 2, yaw_rad: 3 } }))).toBeNull();
    expect(poseFromStatus(msg({ topic: '/r/status', schema: 'Generic', fields: { x_m: 1, y_m: 2, yaw_rad: Infinity } }))).toBeNull();
  });
});
