import { createContext, useContext, useEffect, useMemo, useState, useSyncExternalStore } from 'react';
import type { TelemetryStore } from './telemetryStore';
import type { GeometryListing } from './types';

export const StoreContext = createContext<TelemetryStore | null>(null);

export function useTelemetryStore(): TelemetryStore {
  const s = useContext(StoreContext);
  if (!s) throw new Error('StoreContext missing');
  return s;
}

/**
 * Re-renders when the (coalesced) store version changes; `select` runs once per version (and again
 * when `deps` change). Values that depend on wall-clock time (ages) should include `useTick()`.
 */
export function useStore<T>(select: (s: TelemetryStore) => T, deps: readonly unknown[] = []): T {
  const store = useTelemetryStore();
  const version = useSyncExternalStore(store.subscribe, store.getVersion, store.getVersion);
  // eslint-disable-next-line react-hooks/exhaustive-deps
  return useMemo(() => select(store), [store, version, ...deps]);
}

/** A counter that increments every `ms` milliseconds (drives age/staleness displays). */
export function useTick(ms: number): number {
  const [n, setN] = useState(0);
  useEffect(() => {
    const id = setInterval(() => setN((x) => x + 1), ms);
    return () => clearInterval(id);
  }, [ms]);
  return n;
}

export interface CommandApi {
  send(deviceId: string, name: string, args?: Record<string, string>): Promise<{ ok: boolean; message: string }>;
  /** Virtual-device management (the server validates and authorizes; optional so partial fakes stay valid). */
  createDevice?(id: string, type: string, config?: Record<string, string>): Promise<{ ok: boolean; message: string }>;
  removeDevice?(id: string): Promise<{ ok: boolean; message: string }>;
  /** The geometries this identity may load, and OGEN's availability (null when the server has no geometry service). */
  listGeometry?(): Promise<GeometryListing | null>;
  /** Intelligence: analysis of live telemetry or of a stored session (optional so partial fakes stay valid). */
  analyze?(kind: 'live' | 'recording', id?: string): Promise<{ ok: boolean; report: import('../lib/analysis').AnalysisReport | null; text: string }>;
}
export const CommandContext = createContext<CommandApi | null>(null);
export function useCommands(): CommandApi | null {
  return useContext(CommandContext);
}

export interface RecordingApi {
  start(label: string): Promise<{ ok: boolean; text: string }>;
  stop(): Promise<{ ok: boolean; text: string }>;
  list(): Promise<{ ok: boolean; sessions: import('./types').RecordingSession[]; text: string }>;
  open(id: string): Promise<{ ok: boolean; text: string }>;
  close(): Promise<{ ok: boolean; text: string }>;
  playback(command: string, args?: Record<string, string>): Promise<{ ok: boolean; text: string }>;
}
export const RecordingContext = createContext<RecordingApi | null>(null);
export function useRecording(): RecordingApi | null {
  return useContext(RecordingContext);
}
