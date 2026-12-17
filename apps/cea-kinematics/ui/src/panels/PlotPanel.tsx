import { useEffect, useMemo, useRef } from 'react';
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { Empty, usePanelConfig } from '../components/common';
import { extractSeries, numericFields, seriesKey, type SeriesSpec } from '../lib/series';
import { useStore, useTelemetryStore } from '../store/useStore';
import type { PanelProps } from './types';

// blue, orange, yellow first (the reference's three series), then further distinct hues
const COLORS = ['#4f9deb', '#ee7b4d', '#f2dc6b', '#7ccf8e', '#b58df0', '#4fc7c0', '#f06292', '#c0c0c8'];
const WINDOWS = [10, 30, 60, 120];
const MAX_SERIES = 8;

interface PlotConfig {
  series: SeriesSpec[];
  windowS: number;
  addTopic: string;
  seeded: boolean; // the default series were chosen once; clearing them is respected afterwards
}

/** Time-series plot: dark canvas, fine grid, point markers, legend overlay at the top right. */
export function PlotPanel({ node }: PanelProps) {
  const [cfg, setCfg] = usePanelConfig<PlotConfig>(node, { series: [], windowS: 30, addTopic: '', seeded: false });
  const store = useTelemetryStore();
  const host = useRef<HTMLDivElement>(null);
  const plot = useRef<uPlot | null>(null);

  const view = useStore(
    (s) => {
      const topics = s.topicNames().filter((t) => (s.buffer(t)?.messages.length ?? 0) > 0 && s.buffer(t)?.schema !== 'CameraFrame');
      const addTopic = topics.includes(cfg.addTopic) ? cfg.addTopic : (topics[0] ?? '');
      const sample = addTopic ? s.at(addTopic, null) : undefined;
      const cursor = s.cursorNs();
      const to = cursor ?? 0n;
      const from = to - BigInt(cfg.windowS) * 1_000_000_000n;
      return {
        topics,
        addTopic,
        fields: sample ? numericFields(sample) : [],
        data: cursor === null ? null : extractSeries(s, cfg.series, from, to),
        live: s.mode === 'live',
        basis: s.basis,
      };
    },
    [cfg.series, cfg.windowS, cfg.addTopic],
  );

  // First data: plot something useful by default (IMU acceleration, else a scalar, else GPS altitude).
  useEffect(() => {
    if (cfg.seeded || view.topics.length === 0) return;
    const pick = (schema: string, fields: string[]): SeriesSpec[] | null => {
      const topic = view.topics.find((t) => store.buffer(t)?.schema === schema);
      return topic ? fields.map((field) => ({ topic, field })) : null;
    };
    const series = pick('Imu', ['ax', 'ay', 'az']) ?? pick('Scalar', ['value']) ?? pick('GpsFix', ['altitude_m']);
    if (series) setCfg({ series, seeded: true });
  }, [cfg.seeded, view.topics, store, setCfg]);

  // The chart's host <div> only exists once there is telemetry; (re)create the chart when it appears.
  const hasHost = view.topics.length > 0;
  const seriesSig = useMemo(() => cfg.series.map(seriesKey).join('|') + `@${cfg.windowS}`, [cfg.series, cfg.windowS]);

  useEffect(() => {
    const el = host.current;
    if (!el || cfg.series.length === 0) return;
    const axis = { stroke: '#8a8a94', grid: { stroke: '#232329', width: 1 }, ticks: { stroke: '#232329', width: 1 }, font: '10.5px Inter, Segoe UI Variable Text, Segoe UI, system-ui, sans-serif' };
    const opts: uPlot.Options = {
      width: Math.max(el.clientWidth, 120),
      height: Math.max(el.clientHeight, 80),
      padding: [8, 12, 0, 0],
      scales: { x: { time: true } },
      axes: [
        {
          ...axis,
          size: 24,
          gap: 2,
          space: 80,
          values: (_u: uPlot, vals: number[]) => vals.map((v) => new Date(v * 1000).toLocaleTimeString([], { hour12: false })),
        },
        { ...axis, size: 32, gap: 2 },
      ],
      series: [
        {},
        ...cfg.series.map((s, i) => {
          const color = COLORS[i % COLORS.length] as string;
          return { label: `${s.topic}.${s.field}`, stroke: color, width: 1, spanGaps: true, points: { show: true, size: 3, fill: color, stroke: color } };
        }),
      ],
      legend: { show: false },
      cursor: { drag: { x: false, y: false }, points: { show: false } },
    };
    const u = new uPlot(opts, [[], ...cfg.series.map(() => [])] as uPlot.AlignedData, el);
    plot.current = u;
    const ro = new ResizeObserver(() => u.setSize({ width: Math.max(el.clientWidth, 120), height: Math.max(el.clientHeight, 80) }));
    ro.observe(el);
    return () => {
      ro.disconnect();
      u.destroy();
      plot.current = null;
    };
  }, [seriesSig, hasHost]); // eslint-disable-line react-hooks/exhaustive-deps

  // Push new data whenever the (coalesced) store version changes.
  useEffect(() => {
    if (plot.current && view.data && view.data.x.length > 0) plot.current.setData([view.data.x, ...view.data.y] as uPlot.AlignedData);
  }, [view.data]);

  const add = (field: string) => {
    const spec = { topic: view.addTopic, field };
    if (cfg.series.length >= MAX_SERIES || cfg.series.some((s) => seriesKey(s) === seriesKey(spec))) return;
    setCfg({ series: [...cfg.series, spec] });
  };

  if (view.topics.length === 0) return <Empty>No numeric telemetry yet.</Empty>;
  const timeLabel = view.basis === 'receive' ? 'receive time' : 'device time';
  return (
    <div className="panel plot-panel">
      <div className="panel-overlay">
        <select aria-label="Series topic" value={view.addTopic} onChange={(e) => setCfg({ addTopic: e.target.value })}>
          {view.topics.map((t) => (
            <option key={t}>{t}</option>
          ))}
        </select>
        <select aria-label="Add series field" value="" onChange={(e) => e.target.value && add(e.target.value)}>
          <option value="">+ series…</option>
          {view.fields.map((f) => (
            <option key={f}>{f}</option>
          ))}
        </select>
        <select aria-label="Time window" value={cfg.windowS} onChange={(e) => setCfg({ windowS: Number(e.target.value) })}>
          {WINDOWS.map((w) => (
            <option key={w} value={w}>
              {w} s
            </option>
          ))}
        </select>
      </div>
      <div className="plot-host" ref={host}>
        {cfg.series.length === 0 && <Empty>Hover the panel and add one or more numeric fields to plot.</Empty>}
      </div>
      {cfg.series.length > 0 && (
        <div className="plot-legend" aria-label="Series legend">
          <div className="row x">x: timestamp ({timeLabel}, {view.live ? 'live' : 'at cursor'})</div>
          {cfg.series.map((s, i) => (
            <div key={seriesKey(s)} className="row">
              <span className="swatch" style={{ background: COLORS[i % COLORS.length] }} />
              <span className="name">y: {s.topic}.{s.field}</span>
              <button className="icon" aria-label={`Remove ${seriesKey(s)}`} onClick={() => setCfg({ series: cfg.series.filter((x) => seriesKey(x) !== seriesKey(s)) })}>
                ×
              </button>
            </div>
          ))}
        </div>
      )}
    </div>
  );
}
