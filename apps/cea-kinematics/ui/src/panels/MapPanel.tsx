import { useEffect, useRef } from 'react';
import { Empty, SourceBadge, usePanelConfig } from '../components/common';
import { formatLatLon, niceLength, toEnu } from '../lib/geo';
import { useStore } from '../store/useStore';
import { sourceOf, type GpsPoint } from '../store/types';
import type { PanelProps } from './types';

export interface MapView {
  scale: number; // pixels per metre
  cx: number; // metres east at canvas centre
  cy: number; // metres north at canvas centre
}

/** Fits ENU points (metres) into a w x h canvas with a margin; always yields a finite, positive scale. */
export function fitView(pts: readonly { east: number; north: number }[], w: number, h: number, margin = 36): MapView {
  if (pts.length === 0) return { scale: 1, cx: 0, cy: 0 };
  let minE = Infinity, maxE = -Infinity, minN = Infinity, maxN = -Infinity;
  for (const p of pts) {
    minE = Math.min(minE, p.east); maxE = Math.max(maxE, p.east);
    minN = Math.min(minN, p.north); maxN = Math.max(maxN, p.north);
  }
  const spanE = Math.max(maxE - minE, 10); // at least 10 m so a stationary drone is not infinitely zoomed
  const spanN = Math.max(maxN - minN, 10);
  const scale = Math.max(Math.min((w - 2 * margin) / spanE, (h - 2 * margin) / spanN), 1e-6);
  return { scale, cx: (minE + maxE) / 2, cy: (minN + maxN) / 2 };
}

export function MapPanel({ node }: PanelProps) {
  const [cfg, setCfg] = usePanelConfig(node, { device: '' });
  const canvas = useRef<HTMLCanvasElement>(null);
  const data = useStore(
    (s) => {
      const ids = s.devices.filter((d) => d.capabilities.some((c) => c.schema === 'GpsFix')).map((d) => d.id);
      const device = ids.includes(cfg.device) ? cfg.device : (ids[0] ?? '');
      const cursor = s.cursorNs();
      const pts: GpsPoint[] = device ? s.trackUpTo(device, cursor) : [];
      const topic = s.devices.find((d) => d.id === device)?.capabilities.find((c) => c.schema === 'GpsFix')?.topic ?? '';
      return { ids, device, pts, latest: topic ? s.at(topic) : undefined };
    },
    [cfg.device],
  );

  useEffect(() => {
    const c = canvas.current;
    const ctx = c?.getContext('2d');
    if (!c || !ctx) return;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth || 300;
    const h = c.clientHeight || 200;
    c.width = Math.round(w * dpr);
    c.height = Math.round(h * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#10151c';
    ctx.fillRect(0, 0, w, h);
    const first = data.pts[0];
    if (!first) return;
    const enu = data.pts.map((p) => toEnu(first.lat, first.lon, p.lat, p.lon));
    const v = fitView(enu, w, h);
    const px = (e: number) => w / 2 + (e - v.cx) * v.scale;
    const py = (n: number) => h / 2 - (n - v.cy) * v.scale;

    // grid in metres
    const step = niceLength(60 / v.scale);
    ctx.strokeStyle = '#222b36';
    ctx.fillStyle = '#6b7685';
    ctx.font = '10px sans-serif';
    ctx.lineWidth = 1;
    const e0 = Math.floor((v.cx - w / 2 / v.scale) / step) * step;
    for (let e = e0; px(e) < w; e += step) {
      ctx.beginPath(); ctx.moveTo(px(e), 0); ctx.lineTo(px(e), h); ctx.stroke();
      ctx.fillText(`${Math.round(e)} m`, px(e) + 2, h - 3);
    }
    const n0 = Math.floor((v.cy - h / 2 / v.scale) / step) * step;
    for (let n = n0; py(n) > 0; n += step) {
      ctx.beginPath(); ctx.moveTo(0, py(n)); ctx.lineTo(w, py(n)); ctx.stroke();
      ctx.fillText(`${Math.round(n)} m`, 3, py(n) - 2);
    }
    // trajectory (red where the receiver had no fix)
    ctx.lineWidth = 2;
    for (let i = 1; i < enu.length; i++) {
      const a = enu[i - 1]!, b = enu[i]!;
      ctx.strokeStyle = (data.pts[i]!.fixType === 0) ? '#e57373' : '#4fc3f7';
      ctx.beginPath(); ctx.moveTo(px(a.east), py(a.north)); ctx.lineTo(px(b.east), py(b.north)); ctx.stroke();
    }
    // start + current
    ctx.fillStyle = '#81c784';
    ctx.beginPath(); ctx.arc(px(enu[0]!.east), py(enu[0]!.north), 4, 0, Math.PI * 2); ctx.fill();
    const cur = enu[enu.length - 1]!;
    ctx.strokeStyle = '#ffb74d'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(px(cur.east), py(cur.north), 7, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(px(cur.east) - 11, py(cur.north)); ctx.lineTo(px(cur.east) + 11, py(cur.north));
    ctx.moveTo(px(cur.east), py(cur.north) - 11); ctx.lineTo(px(cur.east), py(cur.north) + 11); ctx.stroke();
    // scale bar
    const len = niceLength(w / 4 / v.scale);
    ctx.strokeStyle = '#cfd6df'; ctx.fillStyle = '#cfd6df';
    ctx.beginPath(); ctx.moveTo(12, h - 18); ctx.lineTo(12 + len * v.scale, h - 18); ctx.stroke();
    ctx.fillText(`${len} m`, 12, h - 22);
  }, [data.pts]);

  if (data.ids.length === 0) return <Empty>No device advertises a GPS capability.</Empty>;
  const last = data.pts[data.pts.length - 1];
  const lost = last?.fixType === 0;
  return (
    <div className="panel map-panel">
      <div className="panel-bar">
        <select aria-label="GPS device" value={data.device} onChange={(e) => setCfg({ device: e.target.value })}>
          {data.ids.map((id) => (
            <option key={id}>{id}</option>
          ))}
        </select>
        {data.latest && <SourceBadge source={sourceOf(data.latest)} />}
        <span className="dim">{data.pts.length} fixes</span>
        {lost && <span className="pill pill-health-error">NO FIX</span>}
      </div>
      <canvas ref={canvas} className="map-canvas" aria-label="GPS trajectory" />
      <div className="panel-foot dim">
        {last ? `${formatLatLon(last.lat, last.lon)} · alt ${last.alt.toFixed(1)} m · fix ${last.fixType}` : 'Waiting for GPS fixes…'}
        {' · '}
        {data.latest && sourceOf(data.latest) === 'simulated' ? 'SIMULATED positioning, ' : ''}local east/north view, no map tiles
      </div>
    </div>
  );
}
