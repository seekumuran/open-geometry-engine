import type { Message } from '../protocol/message';
import type { TelemetryStore } from '../store/telemetryStore';

export interface SeriesSpec {
  topic: string;
  field: string;
}
export const seriesKey = (s: SeriesSpec): string => `${s.topic}:${s.field}`;

export interface SeriesData {
  /** x values: Unix seconds (uPlot time scale), ascending, unique. */
  x: number[];
  /** one y array per spec (same length as x); null where that series has no sample. */
  y: (number | null)[][];
  /** samples that matched a spec, per spec (for the legend and tests). */
  counts: number[];
}

export const nsToSeconds = (ns: bigint): number => Number(ns / 1000n) / 1e6; // keeps ms precision for current epochs

/** Numeric (finite) field names of a message, sorted. */
export function numericFields(m: Message): string[] {
  return Object.entries(m.fields)
    .filter(([, v]) => typeof v === 'number' && Number.isFinite(v))
    .map(([k]) => k)
    .sort();
}

/** Builds aligned uPlot data for `specs` over [fromNs, toNs] from the store's bounded buffers. */
export function extractSeries(store: TelemetryStore, specs: readonly SeriesSpec[], fromNs: bigint, toNs: bigint): SeriesData {
  const perSpec: Map<number, number>[] = specs.map(() => new Map());
  const xs = new Set<number>();
  specs.forEach((spec, i) => {
    for (const m of store.window(spec.topic, fromNs, toNs)) {
      const v = m.fields[spec.field];
      if (typeof v !== 'number' || !Number.isFinite(v)) continue;
      const x = nsToSeconds(store.timeOf(m));
      (perSpec[i] as Map<number, number>).set(x, v);
      xs.add(x);
    }
  });
  const x = [...xs].sort((a, b) => a - b);
  return {
    x,
    y: perSpec.map((mp) => x.map((t) => mp.get(t) ?? null)),
    counts: perSpec.map((mp) => mp.size),
  };
}
