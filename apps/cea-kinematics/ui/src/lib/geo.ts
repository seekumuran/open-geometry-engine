const R_EARTH_M = 6_378_137;
const DEG = Math.PI / 180;

export interface Enu {
  east: number;
  north: number;
}

/**
 * Local east/north offset in metres of (lat, lon) from an origin, using a small-area equirectangular
 * approximation (error is negligible within a few km, which is all a field drone covers).
 */
export function toEnu(originLat: number, originLon: number, lat: number, lon: number): Enu {
  return {
    east: (lon - originLon) * DEG * R_EARTH_M * Math.cos(originLat * DEG),
    north: (lat - originLat) * DEG * R_EARTH_M,
  };
}

export function formatLatLon(lat: number, lon: number): string {
  const f = (v: number, pos: string, neg: string) => `${Math.abs(v).toFixed(6)}° ${v >= 0 ? pos : neg}`;
  return `${f(lat, 'N', 'S')}, ${f(lon, 'E', 'W')}`;
}

/** A "nice" scale-bar length (1, 2, 5 x 10^n metres) not exceeding maxMeters. */
export function niceLength(maxMeters: number): number {
  if (!(maxMeters > 0)) return 1;
  const exp = Math.floor(Math.log10(maxMeters));
  const base = 10 ** exp;
  for (const m of [5, 2, 1]) if (m * base <= maxMeters) return m * base;
  return base;
}
