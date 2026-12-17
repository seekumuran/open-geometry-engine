import { useCallback, useRef, useState } from 'react';
import { Actions, type TabNode } from 'flexlayout-react';
import type { DataSource } from '../store/types';

export function SourceBadge({ source }: { source: DataSource }) {
  const text: Record<DataSource, string> = {
    simulated: 'SIMULATED',
    mock: 'MOCK',
    recorded: 'RECORDED',
    hardware: 'HARDWARE',
    unlabelled: 'UNLABELLED',
  };
  return (
    <span className={`badge badge-${source}`} title={`Data source reported by the message metadata: ${source}`}>
      {text[source]}
    </span>
  );
}

export function Empty({ children }: { children: React.ReactNode }) {
  return <div className="empty">{children}</div>;
}

/**
 * Per-panel configuration persisted inside the flexlayout model (and so in the saved layout).
 * Patches are applied from event handlers/effects only: the model update (which re-renders the
 * layout) must never run inside a React state updater, i.e. during rendering.
 */
export function usePanelConfig<T extends object>(node: TabNode | undefined, defaults: T): [T, (patch: Partial<T>) => void] {
  const [cfg, setCfg] = useState<T>(() => ({ ...defaults, ...((node?.getConfig() as Partial<T> | undefined) ?? {}) }));
  const latest = useRef(cfg);
  const patch = useCallback(
    (p: Partial<T>) => {
      const next = { ...latest.current, ...p };
      latest.current = next;
      setCfg(next);
      node?.getModel().doAction(Actions.updateNodeAttributes(node.getId(), { config: next }));
    },
    [node],
  );
  return [cfg, patch];
}

export function formatNs(ns: bigint | null | undefined): string {
  if (ns === null || ns === undefined) return '—';
  const ms = Number(ns / 1_000_000n);
  const d = new Date(ms);
  if (Number.isNaN(d.getTime())) return '—';
  return `${d.toISOString().slice(11, 23)}Z`;
}

/** Wall-clock time of day with a time-zone abbreviation, e.g. "3:48:15.751 PM PST". */
export function formatTod(ns: bigint | null | undefined): string {
  if (ns === null || ns === undefined) return '—';
  const d = new Date(Number(ns / 1_000_000n));
  if (Number.isNaN(d.getTime())) return '—';
  const parts = new Intl.DateTimeFormat('en-US', { hour: 'numeric', minute: '2-digit', second: '2-digit', hour12: true, timeZoneName: 'short' }).formatToParts(d);
  const get = (t: string) => parts.find((p) => p.type === t)?.value ?? '';
  const ms = String(d.getMilliseconds()).padStart(3, '0');
  return `${get('hour')}:${get('minute')}:${get('second')}.${ms} ${get('dayPeriod')} ${get('timeZoneName')}`;
}

export function formatAge(ms: number): string {
  if (!Number.isFinite(ms)) return 'never';
  return ms < 1000 ? `${Math.round(ms)} ms` : `${(ms / 1000).toFixed(1)} s`;
}
