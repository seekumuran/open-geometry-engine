import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Empty } from '../components/common';
import {
  anomalyTotal,
  compareReports,
  fmt,
  pct,
  severityCounts,
  type AnalysisAnomaly,
  type AnalysisReport,
  type Num,
} from '../lib/analysis';
import type { RecordingSession } from '../store/types';
import { useCommands, useRecording } from '../store/useStore';
import type { PanelProps } from './types';

type Source = 'live' | 'recording';
type Section = 'summary' | 'anomalies' | 'channels' | 'devices' | 'topics' | 'compare';
const SECTIONS: { id: Section; label: string }[] = [
  { id: 'summary', label: 'Summary' },
  { id: 'anomalies', label: 'Anomalies' },
  { id: 'channels', label: 'Channels' },
  { id: 'devices', label: 'Reliability' },
  { id: 'topics', label: 'Telemetry' },
  { id: 'compare', label: 'Compare' },
];

const LIVE_REFRESH_MS = 3000;

/** A tiny inline sparkline: the server sends at most 64 bucket means; null buckets break the line. */
export function Spark({ values }: { values: Num[] }) {
  const finite = values.filter((v): v is number => v !== null && Number.isFinite(v));
  if (finite.length < 2) return <span className="dim">–</span>;
  const lo = Math.min(...finite);
  const hi = Math.max(...finite);
  const span = hi - lo || 1;
  const w = 90;
  const h = 18;
  const pts = values
    .map((v, i) => (v === null || !Number.isFinite(v) ? null : `${((i / Math.max(values.length - 1, 1)) * w).toFixed(1)},${(h - 1 - ((v - lo) / span) * (h - 2)).toFixed(1)}`))
    .filter((p): p is string => p !== null)
    .join(' ');
  return (
    <svg className="spark" width={w} height={h} viewBox={`0 0 ${w} ${h}`} aria-hidden="true">
      <polyline points={pts} fill="none" stroke="currentColor" strokeWidth="1.2" />
    </svg>
  );
}

const when = (ns: number): string => {
  const d = new Date(ns / 1e6);
  return Number.isNaN(d.getTime()) ? '–' : d.toISOString().slice(11, 23);
};

function AnomalyRow({ a }: { a: AnalysisAnomaly }) {
  const range = a.expected_lo !== null && a.expected_hi !== null ? `${fmt(a.expected_lo)} … ${fmt(a.expected_hi)}` : a.expected_hi !== null ? `≤ ${fmt(a.expected_hi)}` : a.expected_lo !== null ? `≥ ${fmt(a.expected_lo)}` : '–';
  return (
    <tr className={`sev-${a.severity}`}>
      <td className="num">{when(a.timestamp_ns)}</td>
      <td>
        <span className={`sev sev-${a.severity}`}>{a.severity}</span>
      </td>
      <td>{a.device}</td>
      <td>{a.sensor}</td>
      <td>
        {a.category}
        {a.samples > 1 ? ` ×${a.samples}` : ''}
      </td>
      <td className="num">{fmt(a.measured)}</td>
      <td className="num">{range}</td>
      <td className="why">{a.explanation}</td>
    </tr>
  );
}

function Summary({ r }: { r: AnalysisReport }) {
  const sev = severityCounts(r);
  const q = r.recording;
  return (
    <div className="intel-cards" aria-label="Analysis summary">
      <div>
        <b>{r.messages.toLocaleString()}</b>
        <span>messages analysed</span>
      </div>
      <div>
        <b>{r.devices.length}</b>
        <span>devices · {r.topics.length} topics</span>
      </div>
      <div className={sev.critical > 0 ? 'bad' : ''}>
        <b>{sev.critical}</b>
        <span>critical anomalies</span>
      </div>
      <div className={sev.warning > 0 ? 'warn' : ''}>
        <b>{sev.warning}</b>
        <span>warnings</span>
      </div>
      <div>
        <b>{anomalyTotal(r)}</b>
        <span>anomaly episodes{r.anomalies_dropped > 0 ? ` (${r.anomalies_dropped} not listed)` : ''}</span>
      </div>
      <div>
        <b>{r.geometry.present ? r.geometry.name || 'mesh' : 'none'}</b>
        <span>{r.geometry.present ? `environment geometry, ${r.geometry.triangles.toLocaleString()} triangles` : 'environment geometry'}</span>
      </div>
      {q.analysed && (
        <div className={q.read_errors > 0 || q.truncated || q.state !== 'finalized' ? 'warn' : ''}>
          <b>
            {q.messages_read.toLocaleString()} / {q.messages_expected.toLocaleString()}
          </b>
          <span>
            recording read · {q.state}
            {q.read_errors > 0 ? ` · ${q.read_errors} unreadable` : ''}
            {q.dropped_by_recorder > 0 ? ` · ${q.dropped_by_recorder} dropped when recorded` : ''}
            {q.truncated ? ` · stopped: ${q.truncation_reason}` : ''}
          </span>
        </div>
      )}
      {r.truncated && (
        <div className="warn">
          <b>limit</b>
          <span>channel/topic limit reached; some data not analysed</span>
        </div>
      )}
    </div>
  );
}

function Compare({ a, b }: { a: AnalysisReport; b: AnalysisReport }) {
  const rows = useMemo(() => compareReports(a, b), [a, b]);
  return (
    <table className="kvt" aria-label="Session comparison">
      <thead>
        <tr>
          <th>metric</th>
          <th className="num">{a.source}</th>
          <th className="num">{b.source}</th>
          <th className="num">change</th>
        </tr>
      </thead>
      <tbody>
        {rows.map((m) => (
          <tr key={m.label}>
            <td>
              {m.label}
              {m.estimate ? <span className="est" title="a derived estimate, not a direct measurement"> est.</span> : null}
            </td>
            <td className="num">{fmt(m.a)}</td>
            <td className="num">{fmt(m.b)}</td>
            <td className="num">{m.delta === null ? '–' : (m.delta > 0 ? '+' : '') + fmt(m.delta)}</td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/**
 * Intelligence workspace: summaries, time-series statistics, explainable anomalies and reliability metrics, for live telemetry or for a
 * stored recording. Live and recording results live in separate state and are labelled; analysing a recording never touches playback,
 * and live analysis keeps showing live data while a recording is being replayed.
 */
export function IntelligencePanel(_props: PanelProps) {
  const commands = useCommands();
  const recordings = useRecording();
  const [source, setSource] = useState<Source>('live');
  const [section, setSection] = useState<Section>('summary');
  const [live, setLive] = useState<AnalysisReport | null>(null);
  const [reports, setReports] = useState<Record<string, AnalysisReport>>({});
  const [sessions, setSessions] = useState<RecordingSession[]>([]);
  const [sel, setSel] = useState('');
  const [other, setOther] = useState('');
  const [auto, setAuto] = useState(true);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const alive = useRef(true);
  useEffect(() => {
    alive.current = true;
    return () => {
      alive.current = false;
    };
  }, []);

  const available = commands?.analyze !== undefined;

  const refreshSessions = useCallback(async () => {
    const r = await recordings?.list();
    if (r && r.ok && alive.current) setSessions(r.sessions);
  }, [recordings]);
  useEffect(() => {
    if (source === 'recording') void refreshSessions();
  }, [source, refreshSessions]);

  const runLive = useCallback(async () => {
    if (!commands?.analyze) return;
    const r = await commands.analyze('live');
    if (!alive.current) return;
    if (r.ok && r.report) {
      setLive(r.report);
      setError('');
    } else setError(r.text);
  }, [commands]);

  useEffect(() => {
    if (source !== 'live' || !auto || !available) return;
    void runLive();
    const t = setInterval(() => void runLive(), LIVE_REFRESH_MS);
    return () => clearInterval(t);
  }, [source, auto, available, runLive]);

  const runRecording = useCallback(
    async (id: string): Promise<AnalysisReport | null> => {
      if (!commands?.analyze || id === '') return null;
      setBusy(true);
      try {
        const r = await commands.analyze('recording', id);
        if (!alive.current) return null;
        if (r.ok && r.report) {
          const report = r.report;
          setReports((m) => ({ ...m, [id]: report }));
          setError('');
          return report;
        }
        setError(`${id}: ${r.text}`);
        return null;
      } finally {
        if (alive.current) setBusy(false);
      }
    },
    [commands],
  );

  if (!available) return <Empty>Analysis is not available on this server.</Empty>;

  const report = source === 'live' ? live : (reports[sel] ?? null);
  const compareB = other !== '' ? (reports[other] ?? null) : null;

  return (
    <div className="panel intel">
      <div className="intel-head" role="toolbar" aria-label="Analysis source">
        <div className="seg" role="group" aria-label="Data source">
          <button aria-pressed={source === 'live'} onClick={() => setSource('live')} title="Rolling window of live telemetry (never the replay)">
            Live
          </button>
          <button aria-pressed={source === 'recording'} onClick={() => setSource('recording')} title="A stored .cear session, read-only">
            Recording
          </button>
        </div>
        {source === 'live' ? (
          <>
            <label className="chk">
              <input type="checkbox" checked={auto} onChange={(e) => setAuto(e.target.checked)} aria-label="Auto refresh" /> auto
            </label>
            <button onClick={() => void runLive()} disabled={busy}>
              Analyze now
            </button>
            <span className="mode-note">live window{live ? ` · ${live.messages.toLocaleString()} msgs` : ''}</span>
          </>
        ) : (
          <>
            <select aria-label="Recording to analyze" value={sel} onChange={(e) => setSel(e.target.value)}>
              <option value="">choose a recording…</option>
              {sessions.map((s) => (
                <option key={s.id} value={s.id}>
                  {s.label ? `${s.label} (${s.id})` : s.id}
                </option>
              ))}
            </select>
            <button onClick={() => void runRecording(sel)} disabled={sel === '' || busy}>
              {busy ? 'Analyzing…' : 'Analyze'}
            </button>
            <button className="icon" onClick={() => void refreshSessions()} aria-label="Refresh recordings" title="Refresh the list">
              ↻
            </button>
          </>
        )}
      </div>
      <div className="intel-note" role="note">
        Measured values come straight from the analysed messages; those marked <span className="est">est.</span> are derived estimates. Simulated telemetry says nothing about real-world sensor accuracy.
      </div>
      {error !== '' && (
        <div className="intel-error" role="alert">
          {error}
        </div>
      )}
      <div className="intel-tabs" role="tablist" aria-label="Analysis sections">
        {SECTIONS.map((s) => (
          <button key={s.id} role="tab" aria-selected={section === s.id} onClick={() => setSection(s.id)}>
            {s.label}
          </button>
        ))}
      </div>
      <div className="intel-body" role="tabpanel" aria-label={SECTIONS.find((s) => s.id === section)?.label}>
        {section === 'compare' ? (
          <>
            <div className="intel-compare-pick">
              <span className="dim">compare {sel === '' ? '(choose a recording above)' : sel} with</span>
              <select
                aria-label="Recording to compare with"
                value={other}
                onChange={(e) => {
                  setOther(e.target.value);
                  if (e.target.value !== '' && !reports[e.target.value]) void runRecording(e.target.value);
                }}
              >
                <option value="">choose…</option>
                {sessions
                  .filter((s) => s.id !== sel)
                  .map((s) => (
                    <option key={s.id} value={s.id}>
                      {s.id}
                    </option>
                  ))}
              </select>
              {source === 'recording' && sel !== '' && !reports[sel] && (
                <button onClick={() => void runRecording(sel)} disabled={busy}>
                  Analyze {sel}
                </button>
              )}
            </div>
            {source === 'recording' && report && compareB ? <Compare a={report} b={compareB} /> : <Empty>Pick two recordings (Recording tab) to compare them.</Empty>}
          </>
        ) : !report ? (
          <Empty>{source === 'live' ? 'Waiting for live telemetry…' : 'Choose a recording and press Analyze.'}</Empty>
        ) : section === 'summary' ? (
          <Summary r={report} />
        ) : section === 'anomalies' ? (
          report.anomalies.length === 0 ? (
            <Empty>No anomalies detected.</Empty>
          ) : (
            <table className="kvt intel-anoms" aria-label="Anomalies">
              <thead>
                <tr>
                  <th>time</th>
                  <th>severity</th>
                  <th>device</th>
                  <th>sensor</th>
                  <th>category</th>
                  <th className="num">measured</th>
                  <th className="num">expected</th>
                  <th>why</th>
                </tr>
              </thead>
              <tbody>
                {report.anomalies.map((a, i) => (
                  <AnomalyRow key={`${a.timestamp_ns}-${a.device}-${a.sensor}-${a.category}-${i}`} a={a} />
                ))}
              </tbody>
            </table>
          )
        ) : section === 'channels' ? (
          <table className="kvt" aria-label="Channel statistics">
            <thead>
              <tr>
                <th>device</th>
                <th>channel</th>
                <th className="num">n</th>
                <th className="num">mean</th>
                <th className="num">σ</th>
                <th className="num">min</th>
                <th className="num">median</th>
                <th className="num">p95</th>
                <th className="num">max</th>
                <th className="num">drift/h <span className="est">est.</span></th>
                <th>trend</th>
              </tr>
            </thead>
            <tbody>
              {report.channels.map((c) => (
                <tr key={`${c.device}|${c.topic}|${c.name}`}>
                  <td>{c.device}</td>
                  <td>
                    {c.name}
                    {c.truncated ? <span className="est" title="more samples than the analysis keeps"> partial</span> : null}
                  </td>
                  <td className="num">{c.summary.count}</td>
                  <td className="num">{fmt(c.summary.mean)}</td>
                  <td className="num">{fmt(c.summary.stddev)}</td>
                  <td className="num">{fmt(c.summary.min)}</td>
                  <td className="num">{fmt(c.summary.median)}</td>
                  <td className="num">{fmt(c.summary.p95)}</td>
                  <td className="num">{fmt(c.summary.max)}</td>
                  <td className="num">{fmt(c.drift_per_hour_estimate)}</td>
                  <td>
                    <Spark values={c.spark} />
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        ) : section === 'devices' ? (
          <table className="kvt" aria-label="Device reliability">
            <thead>
              <tr>
                <th>device</th>
                <th className="num">availability</th>
                <th className="num">faults</th>
                <th className="num">recovery mean / max (s)</th>
                <th className="num">restarts</th>
                <th className="num">collisions</th>
                <th className="num">close-range events</th>
                <th className="num">stability <span className="est">est.</span></th>
              </tr>
            </thead>
            <tbody>
              {report.devices.map((d) => (
                <tr key={d.id}>
                  <td>{d.id}</td>
                  <td className="num">{d.status_messages > 1 ? pct(d.availability) : '–'}</td>
                  <td className="num">
                    {d.fault_count}
                    {d.faults.some((f) => f.end_s === null) ? ' (1 open)' : ''}
                  </td>
                  <td className="num">
                    {fmt(d.recovery_mean_s)} / {fmt(d.recovery_max_s)}
                  </td>
                  <td className="num">{d.restarts}</td>
                  <td className="num">{d.collisions}</td>
                  <td className="num">{d.close_range_events}</td>
                  <td className="num">{pct(d.sensor_stability_estimate)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        ) : (
          <table className="kvt" aria-label="Telemetry delivery">
            <thead>
              <tr>
                <th>topic</th>
                <th className="num">n</th>
                <th className="num">Hz</th>
                <th className="num">jitter ms</th>
                <th className="num">gaps</th>
                <th className="num">latency p50 / p95 ms</th>
                <th className="num">lost</th>
                <th className="num">delivery</th>
                <th className="num">delivery <span className="est">est.</span></th>
              </tr>
            </thead>
            <tbody>
              {report.topics.map((t) => (
                <tr key={t.topic}>
                  <td>{t.topic}</td>
                  <td className="num">{t.count}</td>
                  <td className="num">{fmt(t.mean_hz)}</td>
                  <td className="num">{fmt(t.jitter_ms)}</td>
                  <td className="num">{t.gaps}</td>
                  <td className="num">
                    {fmt(t.latency_ms.median)} / {fmt(t.latency_ms.p95)}
                  </td>
                  <td className="num">{t.sequence_lost}</td>
                  <td className="num">{pct(t.delivery_ratio)}</td>
                  <td className="num">{pct(t.delivery_ratio_estimate)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
      </div>
    </div>
  );
}
