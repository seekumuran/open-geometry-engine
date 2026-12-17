import { useState } from 'react';
import { Empty, formatAge, usePanelConfig } from '../components/common';
import { useCommands, useStore, useTick } from '../store/useStore';
import { sourceOf, type DeviceInfo } from '../store/types';
import type { TelemetryStore } from '../store/telemetryStore';
import type { PanelProps } from './types';

const STALE_MS = 3000;
/** Studio's fixed acceptance band around a topic's nominal rate (not a device-reported limit). */
export const TOLERANCE = 0.1;

export interface TopicStats {
  eventsInWindow: number;
  eventsSinceStartup: number;
  windowS: number;
  actualHz: number;
  targetHz: number;
  minHz: number;
  maxHz: number;
  earliestDelayS: number; // receive - device time over the window (real clock offset + latency)
  latestDelayS: number;
  lateUpdates: number; // inter-arrival gaps longer than twice the nominal period
  ageMs: number;
  stale: boolean;
  status: { text: string; level: 'ok' | 'warn' | 'bad' };
}

/** Measures one topic from what actually arrived; nothing here is synthesised. */
export function topicStats(store: TelemetryStore, topic: string, targetHz: number, deviceActive: boolean, playback = false): TopicStats {
  const buf = store.buffer(topic);
  const msgs = buf?.messages ?? [];
  const n = msgs.length;
  const first = msgs[0];
  const last = msgs[n - 1];
  const windowS = first && last ? Number(last.receiveNs - first.receiveNs) / 1e9 : 0;
  const actualHz = windowS > 0 ? (n - 1) / windowS : 0;
  let earliest = Infinity;
  let latest = -Infinity;
  let late = 0;
  const period = targetHz > 0 ? 1 / targetHz : 0;
  msgs.forEach((m, i) => {
    const d = Number(m.receiveNs - m.timestampNs) / 1e9;
    earliest = Math.min(earliest, d);
    latest = Math.max(latest, d);
    const prev = msgs[i - 1];
    if (prev && period > 0 && Number(m.receiveNs - prev.receiveNs) / 1e9 > 2 * period) late++;
  });
  const ageMs = store.ageMs(topic);
  const stale = deviceActive && !playback && ageMs > STALE_MS;  // replayed data has no live arrival clock to go stale
  const minHz = targetHz * (1 - TOLERANCE);
  const maxHz = targetHz * (1 + TOLERANCE);
  let status: TopicStats['status'];
  if (n < 2) status = { text: 'No data received yet.', level: 'warn' };
  else if (stale) status = { text: `No data for ${formatAge(ageMs)}.`, level: 'bad' };
  else if (targetHz > 0 && actualHz < minHz) status = { text: 'Frequency too low.', level: 'warn' };
  else if (targetHz > 0 && actualHz > maxHz) status = { text: 'Frequency too high.', level: 'warn' };
  else status = { text: 'Frequency within the acceptable range.', level: 'ok' };
  return {
    eventsInWindow: n,
    eventsSinceStartup: buf?.total ?? 0,
    windowS,
    actualHz,
    targetHz,
    minHz,
    maxHz,
    earliestDelayS: n ? earliest : 0,
    latestDelayS: n ? latest : 0,
    lateUpdates: late,
    ageMs,
    stale,
    status,
  };
}

export interface Alert {
  level: 'error' | 'warning';
  text: string;
}

/** Device-level problems worth surfacing regardless of the selected topic. */
export function deviceAlerts(d: DeviceInfo): Alert[] {
  const out: Alert[] = [];
  if (d.state === 'faulted') out.push({ level: 'error', text: 'Device is faulted (link lost).' });
  if (d.health.level === 'error') out.push({ level: 'error', text: `Health error: ${d.health.message}` });
  if (d.health.level === 'warning') out.push({ level: 'warning', text: `Health warning: ${d.health.message}` });
  return out;
}

const f6 = (v: number) => v.toFixed(6);

/** Diagnostics: device -> topic hierarchy with live rates, then a key/value detail table for one topic. */
export function DiagnosticsPanel({ node }: PanelProps) {
  const commands = useCommands();
  const [cfg, setCfg] = usePanelConfig(node, { topic: '' });
  const [result, setResult] = useState('');
  const tick = useTick(1000);
  const v = useStore(
    (s) => {
      const caps = s.devices.flatMap((d) => d.capabilities.map((c) => ({ d, c })));
      const sel = caps.find((x) => x.c.topic === cfg.topic) ?? caps[0];
      return {
        status: s.status,
        devices: s.devices,
        stats: new Map(caps.map((x) => [x.c.topic, topicStats(s, x.c.topic, x.c.rate_hz, x.d.state === 'active', s.inPlayback)])),
        device: sel?.d,
        topic: sel?.c.topic ?? '',
        schema: sel?.c.schema ?? '',
        source: sel ? sourceOf(s.at(sel.c.topic, null)) : 'unlabelled',
        malformed: s.malformed,
        playback: s.inPlayback,
      };
    },
    [cfg.topic, tick],
  );

  const run = async (id: string, name: string, args?: Record<string, string>) => {
    if (!commands) return;
    setResult(`${name} ${id}: …`);
    const r = await commands.send(id, name, args);
    setResult(`${name} ${id}: ${r.ok ? 'ok' : 'refused'} — ${r.message}`);
  };

  if (v.devices.length === 0)
    return <Empty>{v.status.phase === 'connected' ? 'No devices visible to this identity.' : `Not connected: ${v.status.detail}`}</Empty>;
  const s = v.stats.get(v.topic);
  const d = v.device;
  const rows: [string, string][] = s
    ? [
        ['Events in window', String(s.eventsInWindow)],
        ['Events since startup', String(s.eventsSinceStartup)],
        ['Duration of window (s)', f6(s.windowS)],
        ['Actual frequency (Hz)', f6(s.actualHz)],
        ['Target frequency (Hz)', f6(s.targetHz)],
        ['Minimum acceptable frequency (Hz)', f6(s.minHz)],
        ['Maximum acceptable frequency (Hz)', f6(s.maxHz)],
        ['Earliest receive delay (s)', f6(s.earliestDelayS)],
        ['Latest receive delay (s)', f6(s.latestDelayS)],
        ['Late update count', String(s.lateUpdates)],
        ['Time since last message', v.playback ? 'n/a (playback)' : formatAge(s.ageMs)],
        ['Schema', v.schema],
        ['Data source', v.source + (v.playback ? ' (replay)' : '')],
      ]
    : [];
  return (
    <div className="panel diag">
      <div className="diag-tree" role="tree" aria-label="Devices">
        {v.devices.map((x) => (
          <div key={x.id} className="diag-group" role="group" aria-label={`${x.id} topics`}>
            <div className="diag-device" aria-label={`Device ${x.id}`}>
              <span className="name">{x.id}</span>
              <span className="dim">{x.type}</span>
              <span className={`st st-${x.state}`}>{x.state}</span>
              <span className={`st hl-${x.health.level}`}>health {x.health.level}</span>
              {x.health.message && <span className="dim msg">{x.health.message}</span>}
            </div>
            {x.capabilities.map((c) => {
              const t = v.stats.get(c.topic);
              return (
                <button
                  key={c.topic}
                  className={`diag-topic ${c.topic === v.topic ? 'sel' : ''}`}
                  role="treeitem"
                  aria-selected={c.topic === v.topic}
                  onClick={() => setCfg({ topic: c.topic })}
                >
                  <span className={`lvl lvl-${t?.status.level ?? 'warn'}`} aria-hidden />
                  <span className="mono topic">{c.topic}</span>
                  <span className="mono num">
                    {t ? t.actualHz.toFixed(1) : '—'} / {c.rate_hz} Hz
                  </span>
                  <span className="mono num dim">{t && !v.playback ? formatAge(t.ageMs) : '—'}</span>
                </button>
              );
            })}
          </div>
        ))}
      </div>
      {d && deviceAlerts(d).map((a, i) => (
        <div key={i} role="alert" className={`diag-alert ${a.level}`}>
          {a.text}
        </div>
      ))}
      <div className="diag-detail-head">
        <span className="mono">{v.topic}</span>
        {s && <span className={`diag-status ${s.status.level}`}>{s.status.text}</span>}
      </div>
      <table className="kvt" aria-label="Topic diagnostics">
        <tbody>
          {rows.map(([k, val]) => (
            <tr key={k}>
              <td>{k}</td>
              <td className="mono">{val}</td>
            </tr>
          ))}
        </tbody>
      </table>
      <div className="diag-actions" aria-label="Fault injection">
        {d?.type === 'quadcopter' && <button onClick={() => void run(d.id, 'gps_dropout', { seconds: '10' })}>Inject GPS dropout (10 s)</button>}
        {d && (
          <button onClick={() => void run(d.id, 'drop_link')} disabled={d.state !== 'active'}>
            Drop link
          </button>
        )}
        {d && (
          <button onClick={() => void run(d.id, 'reconnect')} disabled={d.state !== 'faulted'}>
            Reconnect
          </button>
        )}
      </div>
      <div className="diag-note" aria-live="polite">
        {result || `Acceptable range: nominal rate ±${TOLERANCE * 100}% (Studio default). ${v.malformed} malformed frames dropped.`}
      </div>
    </div>
  );
}
