import { describe, expect, it } from 'vitest';
import { formatLatLon, niceLength, toEnu } from './geo';
import { colorize, COLOR_MODES, decodePointCloud, MAX_POINTS, pointCloudXyz } from './pointcloud';
import { extractSeries, numericFields, nsToSeconds } from './series';
import { TelemetryStore } from '../store/telemetryStore';
import { cloud, gps, imu, msg, T0 } from '../test/fixtures';
import { fitView } from '../panels/MapPanel';
import { dronePath } from '../panels/ThreeDPanel';
import { cloudXyzi } from '../test/fixtures';

describe('geo', () => {
  it('converts small lat/lon offsets to metres', () => {
    const e = toEnu(12.9716, 77.5946, 12.9716, 77.5946);
    expect(e).toEqual({ east: 0, north: 0 });
    const north = toEnu(0, 0, 0.001, 0);
    expect(north.north).toBeGreaterThan(110);
    expect(north.north).toBeLessThan(112);
    expect(Math.abs(north.east)).toBeLessThan(1e-9);
    const east = toEnu(60, 0, 60, 0.001); // longitude degrees shrink with latitude
    expect(east.east).toBeGreaterThan(55);
    expect(east.east).toBeLessThan(56);
  });
  it('formats hemispheres and picks 1-2-5 scale lengths', () => {
    expect(formatLatLon(12.5, -77.25)).toBe('12.500000° N, 77.250000° W');
    expect(formatLatLon(-1, 1)).toContain('S');
    expect(niceLength(73)).toBe(50);
    expect(niceLength(19)).toBe(10);
    expect(niceLength(2.4)).toBe(2);
    expect(niceLength(0)).toBe(1);
  });
});

describe('point cloud', () => {
  it('decodes an unaligned xyz blob into floats', () => {
    const m = cloud(0, 4);
    const padded = new Uint8Array(m.blob!.length + 3);
    padded.set(m.blob!, 3);
    m.blob = padded.subarray(3); // odd byteOffset: a Float32Array view would throw
    const xyz = pointCloudXyz(m)!;
    expect(xyz).toHaveLength(12);
    expect(xyz[3]).toBeCloseTo(Math.cos(1), 5);
    expect(decodePointCloud(m)!.intensity).toBeNull();
  });
  it('decodes stride-16 clouds with a per-point intensity', () => {
    const c = decodePointCloud(cloudXyzi(0, 5))!;
    expect(c.xyz).toHaveLength(15);
    expect(c.intensity).toHaveLength(5);
    expect(c.intensity![2]).toBeCloseTo(0.2, 5);
    expect(c.xyz[3]).toBeCloseTo(Math.cos(1), 5);
  });
  it('rejects inconsistent or non-cloud messages', () => {
    const m = cloud(0, 4);
    m.fields['point_count'] = 5;
    expect(pointCloudXyz(m)).toBeNull();
    expect(pointCloudXyz(gps(0))).toBeNull();
    const odd = cloud(0, 2);
    odd.fields['point_stride'] = 20; // neither 12 nor 16
    expect(pointCloudXyz(odd)).toBeNull();
    const lying = cloud(0, 2);
    lying.fields['point_stride'] = 16; // blob is 24 bytes, not 32
    expect(decodePointCloud(lying)).toBeNull();
  });
  it('handles a large synthetic cloud and caps what it renders', () => {
    const n = 200_000;
    const xyz = new Float32Array(n * 3).map((_, i) => (i % 97) * 0.01);
    const inten = new Float32Array(n).map((_, i) => (i % 10) / 10);
    const col = new Float32Array(n * 3);
    for (const mode of COLOR_MODES.map((m) => m.id)) {
      const [lo, hi] = colorize(xyz, inten, col, mode);
      expect(hi).toBeGreaterThanOrEqual(lo);
      expect(col.every((c) => c >= 0 && c <= 1)).toBe(true);
    }
    expect(MAX_POINTS).toBeGreaterThanOrEqual(n);
  });
  it('colour modes use fixed scales, so colours are stable between frames', () => {
    const xyz = Float32Array.from([0, 0, 0, 1, 0, 14]);
    const col = new Float32Array(6);
    expect(colorize(xyz, null, col, 'height')).toEqual([-2, 10]);
    expect(col[1]).toBeGreaterThan(col[4]!); // z = 0 is orange/yellow (green channel up), z = 14 is magenta (none)
    expect(Array.from(col.slice(3))).toEqual([1, 0, 1]); // z = 14 clamps to the magenta end
    expect(colorize(Float32Array.from([0, 0, 0]), null, new Float32Array(3), 'range')).toEqual([0, 60]);
    colorize(xyz, null, col, 'flat');
    expect(col[0]).toBe(col[3]);
    expect(colorize(new Float32Array(0), null, new Float32Array(0), 'range')).toEqual([0, 60]);
  });
  it('shaded mode: hue follows range, brightness follows intensity', () => {
    const xyz = Float32Array.from([10, 0, 0, 10, 0, 0]); // same range
    const inten = Float32Array.from([0.05, 0.95]);
    const col = new Float32Array(6);
    colorize(xyz, inten, col, 'shaded');
    const lum = (o: number) => col[o]! + col[o + 1]! + col[o + 2]!;
    expect(lum(3)).toBeGreaterThan(lum(0)); // reflective surface is brighter at equal distance
    colorize(Float32Array.from([2, 0, 0, 50, 0, 0]), Float32Array.from([1, 1]), col, 'shaded');
    expect(col[0]).toBeGreaterThan(col[3]!); // near is red, far is not
    // intensity-only mode on a cloud without intensity falls back to range instead of failing
    expect(colorize(xyz, null, col, 'intensity')).toEqual([0, 60]);
  });
});

describe('series extraction', () => {
  it('aligns series on a shared time axis with nulls for gaps, within the window', () => {
    const s = new TelemetryStore(0, () => 0);
    for (let i = 0; i < 10; i++) s.push(imu(i));
    for (let i = 0; i < 10; i += 2) s.push(gps(i));
    const d = extractSeries(
      s,
      [{ topic: '/drone-1/imu', field: 'ax' }, { topic: '/drone-1/gps', field: 'altitude_m' }],
      T0 + 200_000_000n,
      T0 + 600_000_000n,
    );
    expect(d.x).toHaveLength(5);
    expect([...d.x].sort((a, b) => a - b)).toEqual(d.x);
    expect(d.y[0]).toEqual([2, 3, 4, 5, 6]);
    expect(d.y[1]).toEqual([32, null, 34, null, 36]);
    expect(d.counts).toEqual([5, 3]);
  });
  it('skips missing fields, non-numeric values and unknown topics', () => {
    const s = new TelemetryStore(0, () => 0);
    s.push(imu(0));
    const d = extractSeries(s, [{ topic: '/drone-1/imu', field: 'nope' }, { topic: '/x', field: 'y' }], 0n, T0 * 2n);
    expect(d.x).toEqual([]);
    expect(d.counts).toEqual([0, 0]);
    expect(numericFields(msg({ topic: '/t', schema: 'G', fields: { a: 1, b: 'x', c: null, d: NaN, e: 2.5 } }))).toEqual(['a', 'e']);
  });
  it('keeps millisecond precision for current-epoch nanosecond timestamps', () => {
    expect(nsToSeconds(T0 + 123_000_000n)).toBeCloseTo(1_800_000_000.123, 3);
  });
});

describe('map + 3D helpers', () => {
  it('fits any trajectory with a finite positive scale', () => {
    const v = fitView([{ east: 0, north: 0 }, { east: 100, north: 50 }], 400, 300);
    expect(v.scale).toBeGreaterThan(0);
    expect(v.cx).toBe(50);
    expect(v.cy).toBe(25);
    const single = fitView([{ east: 5, north: 5 }], 400, 300);
    expect(Number.isFinite(single.scale)).toBe(true);
    expect(fitView([], 400, 300).scale).toBe(1);
    expect(fitView([{ east: 0, north: 0 }, { east: 1e6, north: 1e6 }], 10, 10).scale).toBeGreaterThan(0);
  });
  it('builds the drone path relative to the first fix, Z-up', () => {
    const p = dronePath([
      { lat: 12.0, lon: 77.0, alt: 30 },
      { lat: 12.001, lon: 77.0, alt: 35 },
    ]);
    expect(p[0]).toEqual({ x: 0, y: 0, z: 0 });
    expect(p[1]!.y).toBeGreaterThan(100);
    expect(p[1]!.z).toBe(5);
    expect(dronePath([])).toEqual([]);
  });
});
