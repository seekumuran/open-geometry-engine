import type { Message } from '../protocol/message';

export const MAX_POINTS = 500_000; // render cap; the server limit is 4M

export interface PointCloud {
  /** x, y, z triples (metres, sensor frame). */
  xyz: Float32Array;
  /** One reflectivity value in [0, 1] per point, or null for a cloud without intensity. */
  intensity: Float32Array | null;
}

/**
 * Decodes a PointCloud message: little-endian float32, stride 12 (x y z) or 16 (x y z intensity).
 * Returns null for anything inconsistent (wrong schema, stride, or blob size).
 */
export function decodePointCloud(m: Message): PointCloud | null {
  if (m.schema !== 'PointCloud' || !m.blob) return null;
  const count = m.fields['point_count'];
  const stride = m.fields['point_stride'];
  if (typeof count !== 'number' || (stride !== 12 && stride !== 16) || m.blob.length !== count * stride) return null;
  const n = Math.min(count, MAX_POINTS);
  const xyz = new Float32Array(n * 3);
  const intensity = stride === 16 ? new Float32Array(n) : null;
  const dv = new DataView(m.blob.buffer, m.blob.byteOffset, m.blob.byteLength);
  const words = stride / 4;
  for (let i = 0; i < n; i++) {
    xyz[i * 3] = dv.getFloat32(i * stride, true);
    xyz[i * 3 + 1] = dv.getFloat32(i * stride + 4, true);
    xyz[i * 3 + 2] = dv.getFloat32(i * stride + 8, true);
    if (intensity) intensity[i] = dv.getFloat32(i * stride + (words - 1) * 4, true);
  }
  return { xyz, intensity };
}

/** Convenience for callers that only need positions. */
export function pointCloudXyz(m: Message): Float32Array | null {
  return decodePointCloud(m)?.xyz ?? null;
}

export type ColorMode = 'shaded' | 'intensity' | 'range' | 'height' | 'flat';
export const COLOR_MODES: { id: ColorMode; label: string }[] = [
  { id: 'shaded', label: 'range + intensity' },
  { id: 'intensity', label: 'intensity' },
  { id: 'range', label: 'range' },
  { id: 'height', label: 'height' },
  { id: 'flat', label: 'flat' },
];

/** Fixed colour scales (stable between frames): metres of range from the sensor, metres of z. */
export const RANGE_SCALE: [number, number] = [0, 60];
export const HEIGHT_SCALE: [number, number] = [-2, 10];

/** Hue ramp red -> yellow -> green -> cyan -> blue -> magenta for t in [0, 1]. */
export function ramp(t: number, out: Float32Array, o: number): void {
  const h = Math.min(1, Math.max(0, t)) * 5; // sector 0..5
  const i = Math.min(4, Math.floor(h));
  const f = h - i;
  const [r, g, b] = [
    [1, f, 0],
    [1 - f, 1, 0],
    [0, 1, f],
    [0, 1 - f, 1],
    [f, 0, 1],
  ][i] as [number, number, number];
  out[o] = r;
  out[o + 1] = g;
  out[o + 2] = b;
}

/**
 * Writes per-point RGB (0..1) into `out` (length >= xyz.length). Returns the scale used by the mode.
 * 'shaded' (default): hue from range (near = red ... far = blue), brightness from intensity, so both
 * distance and surface reflectivity (lane paint, car bodies, pavement) stay readable.
 */
export function colorize(xyz: Float32Array, intensity: Float32Array | null, out: Float32Array, mode: ColorMode): [number, number] {
  const n = xyz.length / 3;
  if (mode === 'flat') {
    for (let i = 0; i < n; i++) {
      out[i * 3] = 0.55;
      out[i * 3 + 1] = 0.8;
      out[i * 3 + 2] = 0.7;
    }
    return [0, 0];
  }
  const effective: ColorMode = !intensity && (mode === 'shaded' || mode === 'intensity') ? 'range' : mode;
  const [lo, hi] = effective === 'height' ? HEIGHT_SCALE : effective === 'intensity' ? [0, 1] : RANGE_SCALE;
  const span = hi - lo;
  for (let i = 0; i < n; i++) {
    const x = xyz[i * 3] as number;
    const y = xyz[i * 3 + 1] as number;
    const z = xyz[i * 3 + 2] as number;
    const inten = intensity ? (intensity[i] as number) : 1;
    if (effective === 'height') ramp((z - lo) / span, out, i * 3);
    else if (effective === 'intensity') ramp(0.78 - 0.62 * inten, out, i * 3); // low = blue, high = yellow
    else ramp(Math.hypot(x, y, z) / span, out, i * 3);
    if (mode === 'shaded' && intensity) {
      const k = 0.3 + 0.7 * Math.sqrt(inten);
      out[i * 3] = (out[i * 3] as number) * k;
      out[i * 3 + 1] = (out[i * 3 + 1] as number) * k;
      out[i * 3 + 2] = (out[i * 3 + 2] as number) * k;
    }
  }
  return [lo, hi];
}
