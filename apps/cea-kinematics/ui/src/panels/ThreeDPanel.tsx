import { useEffect, useMemo, useRef, useState } from 'react';
import { Empty, usePanelConfig } from '../components/common';
import { toEnu } from '../lib/geo';
import { decodeTriangleMesh, poseFromStatus, worldToSensor } from '../lib/mesh';
import { COLOR_MODES, decodePointCloud, type ColorMode } from '../lib/pointcloud';
import { DEFAULT_SETTINGS, SceneController, type SceneSettings } from '../lib/scene3d';
import { useStore } from '../store/useStore';
import { sourceOf } from '../store/types';
import type { PanelProps } from './types';

/** Drone positions as a Z-up world path (east, north, altitude above the first fix). */
export function dronePath(track: readonly { lat: number; lon: number; alt: number }[]): { x: number; y: number; z: number }[] {
  const first = track[0];
  if (!first) return [];
  return track.map((p) => {
    const e = toEnu(first.lat, first.lon, p.lat, p.lon);
    return { x: e.east, y: e.north, z: p.alt - first.alt };
  });
}

interface ViewConfig extends SceneSettings {
  topDown: boolean;
}

/** 3D viewport: the LiDAR point cloud from the telemetry pipeline, with orbit/pan/zoom and display settings. */
export function ThreeDPanel({ node }: PanelProps) {
  const [cfg, setCfg] = usePanelConfig<ViewConfig>(node, { ...DEFAULT_SETTINGS, topDown: false });
  const host = useRef<HTMLDivElement>(null);
  const scene = useRef<SceneController | null>(null);
  const [error, setError] = useState('');
  const [layers, setLayers] = useState(false);

  const view = useStore((s) => {
    const topic = s.topicsWithSchema('PointCloud')[0] ?? '';
    const gpsDevice = s.devices.find((d) => d.capabilities.some((c) => c.schema === 'GpsFix'))?.id ?? '';
    const cloud = topic ? s.at(topic) : undefined;
    // Environment geometry belongs to a device: only the mesh of the device whose cloud is on screen is drawn (placed by that device's pose).
    const owner = cloud?.deviceId ?? '';
    const meshTopic = owner ? s.topicsWithSchema('TriangleMesh').find((t) => t === `/${owner}/environment`) ?? '' : '';
    const mount = Number(s.devices.find((d) => d.id === owner)?.config['lidar.mount_height_m'] ?? 1.8);
    return {
      topic,
      cloud,
      track: gpsDevice ? s.trackUpTo(gpsDevice) : [],
      meshMsg: meshTopic ? s.at(meshTopic) : undefined,
      pose: owner ? poseFromStatus(s.at(`/${owner}/status`)) : null,
      mount: Number.isFinite(mount) ? mount : 1.8,
    };
  });
  const decoded = useMemo(() => (view.cloud ? decodePointCloud(view.cloud) : null), [view.cloud]);
  // Decoded again only when the mesh's content hash changes (the server republishes the same mesh periodically).
  const meshKey = view.meshMsg ? String(view.meshMsg.fields['content_hash'] ?? '') : '';
  // eslint-disable-next-line react-hooks/exhaustive-deps
  const env = useMemo(() => (view.meshMsg ? decodeTriangleMesh(view.meshMsg) : null), [meshKey]);
  const toSensor = worldToSensor(view.pose, view.mount);
  const envKey = toSensor.map((v) => v.toFixed(4)).join(',');

  useEffect(() => {
    const el = host.current;
    if (!el) return;
    try {
      const sc = new SceneController(el);
      scene.current = sc;
      sc.apply(cfg);
      if (cfg.topDown) sc.topDownView();
      return () => {
        sc.dispose();
        scene.current = null;
      };
    } catch (e) {
      setError(`3D view unavailable (WebGL could not start): ${e instanceof Error ? e.message : String(e)}`);
      return undefined;
    }
    // created once per mount; settings are applied by the effect below
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    scene.current?.apply(cfg);
  }, [cfg]);
  useEffect(() => {
    scene.current?.setPointCloud(decoded);
  }, [decoded]);
  useEffect(() => {
    scene.current?.setDrone(dronePath(view.track));
  }, [view.track, cfg.showTrail]);
  useEffect(() => {
    scene.current?.setEnvironment(env ? [env] : [], toSensor);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [env, envKey]);

  const set = <K extends keyof ViewConfig>(k: K, v: ViewConfig[K]) => setCfg({ [k]: v } as Partial<ViewConfig>);
  const setTop = (on: boolean) => {
    set('topDown', on);
    if (on) scene.current?.topDownView();
    else scene.current?.resetView();
  };
  const n = decoded ? decoded.xyz.length / 3 : 0;
  return (
    <div className="panel three-panel">
      <div className="three-host" ref={host} aria-label="3D view">
        {error && <Empty>{error}</Empty>}
      </div>
      <button className="layers-btn" aria-label="Layers and display settings" aria-expanded={layers} onClick={() => setLayers(!layers)} title="Display settings">
        ≡
      </button>
      {layers && (
        <div className="layers-pop" role="group" aria-label="Display settings">
          <label>
            Colour
            <select aria-label="Colour mode" value={cfg.colorMode} onChange={(e) => set('colorMode', e.target.value as ColorMode)}>
              {COLOR_MODES.map((m) => (
                <option key={m.id} value={m.id}>
                  {m.label}
                </option>
              ))}
            </select>
          </label>
          <label>
            Point size
            <input aria-label="Point size" type="range" min={1} max={8} step={0.5} value={cfg.pointSize} onChange={(e) => set('pointSize', Number(e.target.value))} />
          </label>
          <label>Grid <input type="checkbox" checked={cfg.showGrid} onChange={(e) => set('showGrid', e.target.checked)} /></label>
          <label>Axes <input type="checkbox" checked={cfg.showAxes} onChange={(e) => set('showAxes', e.target.checked)} /></label>
          <label>Drone trail <input type="checkbox" checked={cfg.showTrail} onChange={(e) => set('showTrail', e.target.checked)} /></label>
          <label>
            Environment geometry <input aria-label="Environment geometry" type="checkbox" checked={cfg.showEnvironment !== false} onChange={(e) => set('showEnvironment', e.target.checked)} />
          </label>
          <div className="hint">drag: orbit · right-drag: pan · wheel: zoom · double-click: reset</div>
        </div>
      )}
      <div className="vstrip" role="toolbar" aria-label="Viewport">
        <button onClick={() => scene.current?.zoomBy(0.8)} aria-label="Zoom in" title="Zoom in">
          +
        </button>
        <button onClick={() => scene.current?.zoomBy(1.25)} aria-label="Zoom out" title="Zoom out">
          −
        </button>
        <button onClick={() => setTop(cfg.topDown)} aria-label="Reset view" title="Reset the camera (double-click also resets)">
          ⌖
        </button>
        <button onClick={() => setTop(!cfg.topDown)} aria-pressed={!cfg.topDown} aria-label={cfg.topDown ? 'Switch to 3D view' : 'Switch to top-down view'} title="Toggle perspective / top-down">
          {cfg.topDown ? '2D' : '3D'}
        </button>
      </div>
      <div className="panel-footer">
        {view.cloud
          ? `${view.topic} · ${n.toLocaleString()} pts${decoded?.intensity ? ' · intensity' : ''} · ${view.cloud.frameId} · ${sourceOf(view.cloud)}${env && cfg.showEnvironment !== false ? ` · environment: ${env.name || 'mesh'}, ${env.triangles.toLocaleString()} triangles` : ''}`
          : 'No point cloud received yet.'}
      </div>
    </div>
  );
}
