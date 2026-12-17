import type { FieldValue, Message } from '../protocol/message';

/** Upper bound on a decodable environment mesh (the server publishes at most 200 000; this is a defensive cap on untrusted input). */
export const MAX_MESH_TRIANGLES = 1_000_000;

export interface EnvironmentMesh {
  /** The mesh's content hash (SHA-256 of its canonical encoding): equal keys mean identical geometry, so nothing is rebuilt. */
  key: string;
  name: string;
  triangles: number;
  vertices: number;
  /** x, y, z per vertex, metres, in the CEA ENU frame (x east, y north, z up). */
  positions: Float32Array;
  /** Three vertex indices per triangle. */
  indices: Uint32Array;
}

const toInt = (v: FieldValue | undefined): number | null => {
  const n = typeof v === 'bigint' ? Number(v) : v;
  return typeof n === 'number' && Number.isInteger(n) ? n : null;
};

/**
 * Decodes a `TriangleMesh` message (see robotics::make_triangle_mesh). Returns null for anything that is not exactly what the server
 * publishes: wrong schema or frame, bad counts, a blob of the wrong size, non-finite coordinates, or an index outside the vertex array.
 * Such a message is ignored, never partially drawn.
 */
export function decodeTriangleMesh(m: Message): EnvironmentMesh | null {
  if (m.schema !== 'TriangleMesh' || m.frameId !== 'cea-enu' || m.blob === null) return null;
  const v = toInt(m.fields['vertex_count']);
  const t = toInt(m.fields['triangle_count']);
  const hash = m.fields['content_hash'];
  if (v === null || t === null || v < 3 || t < 1 || t > MAX_MESH_TRIANGLES || v > t * 3) return null;
  if (typeof hash !== 'string' || hash.length !== 64) return null;
  if (m.blob.length !== (v + t) * 12) return null;
  const positions = new Float32Array(m.blob.slice(0, v * 12).buffer); // slice() copies: the view is 4-byte aligned whatever the source offset
  const indices = new Uint32Array(m.blob.slice(v * 12).buffer);
  for (let i = 0; i < positions.length; i++) if (!Number.isFinite(positions[i])) return null;
  for (let i = 0; i < indices.length; i++) if ((indices[i] as number) >= v) return null;
  const name = m.fields['name'];
  return { key: hash, name: typeof name === 'string' ? name : '', triangles: t, vertices: v, positions, indices };
}

export interface RoverPose {
  x: number;
  y: number;
  yaw: number;
}

/** The pose a device reports in its `/status` message (x_m, y_m, yaw_rad), or null when it reports none. */
export function poseFromStatus(m: Message | undefined): RoverPose | null {
  if (!m) return null;
  const f = m.fields;
  const x = f['x_m'];
  const y = f['y_m'];
  const yaw = f['yaw_rad'];
  if (typeof x !== 'number' || typeof y !== 'number' || typeof yaw !== 'number') return null;
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yaw)) return null;
  return { x, y, yaw };
}

/**
 * Column-major 4x4 taking ENU world coordinates into the LiDAR's own frame, the frame the point clouds are expressed in:
 * origin at the sensor (rover position, `mountHeight` above the ground), x forward along the rover's heading, y left, z up.
 * It is exactly the inverse of the transform the simulator's LiDAR applies when it casts rays, so a mesh wall and the points
 * that hit it coincide. With no pose the rover is assumed to be at the world origin, facing +x.
 */
export function worldToSensor(pose: RoverPose | null, mountHeight: number): number[] {
  const { x, y, yaw } = pose ?? { x: 0, y: 0, yaw: 0 };
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, -(c * x + s * y), -(-s * x + c * y), -mountHeight, 1];
}

export function transformPoint(m: readonly number[], p: readonly [number, number, number]): [number, number, number] {
  return [
    (m[0] as number) * p[0] + (m[4] as number) * p[1] + (m[8] as number) * p[2] + (m[12] as number),
    (m[1] as number) * p[0] + (m[5] as number) * p[1] + (m[9] as number) * p[2] + (m[13] as number),
    (m[2] as number) * p[0] + (m[6] as number) * p[1] + (m[10] as number) * p[2] + (m[14] as number),
  ];
}
