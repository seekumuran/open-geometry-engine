import { useState } from 'react';
import { Empty, usePanelConfig } from '../components/common';
import { useCommands, useStore, useTick } from '../store/useStore';
import type { DeviceInfo, GeometryListing, OgenState } from '../store/types';
import type { TelemetryStore } from '../store/telemetryStore';
import { topicStats } from './DiagnosticsPanel';
import type { PanelProps } from './types';

/** Fault kinds the server's fault injector understands (see include/blackbox/robotics/faults.hpp). */
export const FAULT_KINDS = [
  { kind: 'sensor_dropout', label: 'Sensor dropout', needs: null, sensor: null },
  { kind: 'gps_loss', label: 'GPS signal loss', needs: null, sensor: 'gps' },
  { kind: 'lidar_interrupt', label: 'LiDAR interruption', needs: null, sensor: 'lidar' },
  { kind: 'imu_failure', label: 'IMU failure', needs: null, sensor: 'imu' },
  { kind: 'invalid_readings', label: 'Invalid readings', needs: null, sensor: null },
  { kind: 'telemetry_delay', label: 'Telemetry delay', needs: 'delay (s)', sensor: null },
  { kind: 'telemetry_loss', label: 'Telemetry loss', needs: 'loss probability', sensor: null },
] as const;

/** Keys that can only be chosen when a device is created (the server refuses them at runtime). */
export const CREATION_ONLY = new Set(['seed', 'environment', 'flight.trajectory', 'flight.radius_m', 'flight.period_s', 'flight.altitude_m']);

export const DEVICE_TYPES = ['rover', 'quadcopter', 'generic_sensor'] as const;
export const ENVIRONMENTS = ['street', 'open_field', 'obstacle_course', 'empty'] as const;

export function isVirtual(d: DeviceInfo): boolean {
  return d.metadata?.virtual === 'true';
}

/** The latest `/<id>/status` message of a device as plain strings (what the device itself reports about its faults). */
export function deviceStatus(store: TelemetryStore, d: DeviceInfo): Record<string, string> | null {
  const cap = d.capabilities.find((c) => c.kind === 'status');
  const m = cap ? store.at(cap.topic, null) : undefined;
  if (!m) return null;
  return Object.fromEntries(Object.entries(m.fields).map(([k, v]) => [k, String(v)]));
}

/** `key=value` lines to a config map; throws a readable message for a malformed line (the server would refuse it too). */
export function parseConfigLines(text: string): Record<string, string> {
  const out: Record<string, string> = {};
  for (const raw of text.split('\n')) {
    const line = raw.trim();
    if (line === '') continue;
    const eq = line.indexOf('=');
    if (eq <= 0) throw new Error(`"${line.slice(0, 30)}" is not key=value`);
    const key = line.slice(0, eq).trim();
    if (key in out) throw new Error(`duplicate key ${key}`);
    out[key] = line.slice(eq + 1).trim();
  }
  return out;
}

const SENSOR_STATUS_KEYS = /^(.+)\.status$/;

/** What OGEN's state means for a person: it is optional, and "available" never means "running". */
export function ogenLabel(state: OgenState): string {
  switch (state) {
    case 'not-configured':
      return 'not configured (optional)';
    case 'unavailable':
      return 'unavailable';
    case 'available':
      return 'executable present, not running';
    case 'busy':
      return 'building a part';
    case 'failed':
      return 'last call failed';
  }
}

export function DevicesPanel({ node }: PanelProps) {
  const commands = useCommands();
  const [cfg, setCfg] = usePanelConfig(node, { device: '' });
  const [result, setResult] = useState('');
  const [creating, setCreating] = useState(false);
  const [confirmRemove, setConfirmRemove] = useState(false);
  const [form, setForm] = useState({ id: '', type: 'rover' as string, environment: 'street', seed: '', extra: '', mesh: '', meshOffset: '' });
  const [geo, setGeo] = useState<GeometryListing | null>(null);
  const refreshGeometry = () => {
    void commands?.listGeometry?.().then((g) => setGeo(g));
  };
  const [fault, setFault] = useState({ kind: 'sensor_dropout' as string, target: '', seconds: '5', param: '' });
  const [edit, setEdit] = useState({ key: '', value: '' });
  const tick = useTick(1000);
  const v = useStore(
    (s) => {
      const sel = s.devices.find((d) => d.id === cfg.device) ?? s.devices[0];
      return {
        devices: s.devices,
        sel,
        status: s.status,
        playback: s.inPlayback,
        deviceStatus: sel ? deviceStatus(s, sel) : null,
        rates: new Map(
          (sel?.capabilities ?? []).map((c) => [c.topic, topicStats(s, c.topic, c.rate_hz, sel?.state === 'active', s.inPlayback)] as const),
        ),
      };
    },
    [cfg.device, tick],
  );

  const run = async (label: string, p: Promise<{ ok: boolean; message: string }> | undefined) => {
    setResult(`${label}: …`);
    const r = p ? await p : { ok: false, message: 'not available' };
    setResult(`${label}: ${r.ok ? 'ok' : 'refused'} — ${r.message}`);
    return r.ok;
  };

  const d = v.sel;
  const locked = v.playback || !commands;
  const lockHint = v.playback ? 'Disabled during playback: commands act on the live devices.' : undefined;

  const create = async () => {
    let extra: Record<string, string> = {};
    try {
      extra = parseConfigLines(form.extra);
    } catch (e) {
      setResult(`create ${form.id}: refused — ${(e as Error).message}`);
      return;
    }
    const config: Record<string, string> = { ...extra };
    if (form.seed.trim() !== '') config.seed = form.seed.trim();
    if (form.environment !== 'street' || form.type === 'rover') config.environment = form.environment;
    if (form.mesh) config['environment.mesh'] = form.mesh;
    if (form.mesh && form.meshOffset.trim() !== '') config['environment.mesh_offset'] = form.meshOffset.trim();
    if (await run(`create ${form.id}`, commands?.createDevice?.(form.id.trim(), form.type, config))) {
      setCfg({ device: form.id.trim() });
      setCreating(false);
      setForm({ ...form, id: '', extra: '' });
    }
  };

  const applicableFaults = FAULT_KINDS.filter((k) => !k.sensor || d?.capabilities.some((c) => c.kind === k.sensor));
  const sensors = (d?.capabilities ?? []).filter((c) => c.kind !== 'status');
  const faultDef = FAULT_KINDS.find((k) => k.kind === fault.kind);
  const editable = Object.keys(d?.config ?? {})
    .filter((k) => !CREATION_ONLY.has(k))
    .sort();
  const sensorStatus = Object.entries(v.deviceStatus ?? {})
    .map(([k, val]) => [SENSOR_STATUS_KEYS.exec(k)?.[1], val] as const)
    .filter((x): x is readonly [string, string] => x[0] !== undefined);

  const injectFault = () => {
    const args: Record<string, string> = { kind: fault.kind, seconds: fault.seconds };
    if (fault.target) args.target = fault.target;
    if (faultDef?.needs) args.param = fault.param;
    void run(`inject ${fault.kind}`, commands?.send(d!.id, 'inject_fault', args));
  };

  return (
    <div className="panel devs">
      <div className="devs-head">
        <span className="dim">{v.devices.length} device{v.devices.length === 1 ? '' : 's'}</span>
        <button
          onClick={() => {
            if (!creating) refreshGeometry();
            setCreating((c) => !c);
          }}
          disabled={locked}
          title={lockHint ?? 'Create a virtual device'}
          aria-expanded={creating}
        >
          + Virtual device
        </button>
      </div>
      {creating && (
        <form
          className="devs-form"
          aria-label="Create virtual device"
          onSubmit={(e) => {
            e.preventDefault();
            void create();
          }}
        >
          <label>
            id
            <input aria-label="Device id" value={form.id} onChange={(e) => setForm({ ...form, id: e.target.value })} placeholder="rover-2" />
          </label>
          <label>
            type
            <select aria-label="Device type" value={form.type} onChange={(e) => setForm({ ...form, type: e.target.value })}>
              {DEVICE_TYPES.map((t) => (
                <option key={t}>{t}</option>
              ))}
            </select>
          </label>
          <label>
            environment
            <select aria-label="Environment" value={form.environment} onChange={(e) => setForm({ ...form, environment: e.target.value })}>
              {ENVIRONMENTS.map((t) => (
                <option key={t}>{t}</option>
              ))}
            </select>
          </label>
          <label>
            seed
            <input aria-label="Seed" value={form.seed} onChange={(e) => setForm({ ...form, seed: e.target.value })} placeholder="1" inputMode="numeric" />
          </label>
          {geo !== null && (
            <>
              <label>
                geometry
                <select
                  aria-label="Environment geometry"
                  value={form.mesh}
                  onChange={(e) => setForm({ ...form, mesh: e.target.value, environment: e.target.value && form.environment === 'street' ? 'empty' : form.environment })}
                >
                  <option value="">none</option>
                  {geo.meshes.map((m) => (
                    <option key={m.name} value={m.name}>
                      {m.name} ({m.unit} {m.frame}{m.origin === 'ogen-cad-document' ? ', from OGEN' : ''})
                    </option>
                  ))}
                </select>
              </label>
              <label>
                mesh offset (m)
                <input aria-label="Mesh offset" value={form.meshOffset} onChange={(e) => setForm({ ...form, meshOffset: e.target.value })} placeholder="0,0,0" disabled={form.mesh === ''} />
              </label>
              <div className="wide devs-ogen" role="status" aria-label="OGEN status" title={geo.ogen.detail}>
                OGEN: {ogenLabel(geo.ogen.state)}
                {geo.ogen.engine ? ` · ${geo.ogen.engine}` : ''}
                {geo.ogen.calls_failed > 0 ? ` · ${geo.ogen.calls_failed} failed` : ''}
              </div>
            </>
          )}
          <label className="wide">
            sensor / vehicle config (key=value per line)
            <textarea aria-label="Extra configuration" rows={3} value={form.extra} onChange={(e) => setForm({ ...form, extra: e.target.value })} placeholder={'lidar.rings=16\nlidar.range_max_m=40'} />
          </label>
          <div className="row">
            <button type="submit" disabled={form.id.trim() === ''}>
              Create
            </button>
            <button type="button" onClick={() => setCreating(false)}>
              Cancel
            </button>
          </div>
        </form>
      )}
      {v.devices.length === 0 ? (
        <Empty>{v.status.phase === 'connected' ? 'No devices visible to this identity.' : `Not connected: ${v.status.detail}`}</Empty>
      ) : (
        <div className="devs-list" role="listbox" aria-label="Devices">
          {v.devices.map((x) => (
            <button
              key={x.id}
              role="option"
              aria-selected={x.id === d?.id}
              className={`devs-row ${x.id === d?.id ? 'sel' : ''}`}
              onClick={() => {
                setCfg({ device: x.id });
                setConfirmRemove(false);
                setEdit({ key: '', value: '' });
              }}
            >
              <span className="name">{x.id}</span>
              <span className={`badge ${isVirtual(x) ? 'badge-simulated' : 'badge-unlabelled'}`} title={isVirtual(x) ? 'Software-defined device. Not physical hardware.' : 'Not marked as virtual by the server; nothing here is hardware-verified.'}>
                {isVirtual(x) ? 'VIRTUAL' : 'UNVERIFIED'}
              </span>
              <span className="dim">{x.type}</span>
              <span className={`st st-${x.state}`}>{x.state}</span>
              <span className={`st hl-${x.health.level}`}>{x.health.level}</span>
            </button>
          ))}
        </div>
      )}
      {d && (
        <div className="devs-detail" aria-label={`Details of ${d.id}`}>
          <div className="devs-title">
            <span className="mono">{d.id}</span>
            <span className="dim">{d.name}</span>
            <span className={`st hl-${d.health.level}`}>{d.health.message || d.health.level}</span>
          </div>
          {isVirtual(d) && (
            <div className="diag-note">
              Virtual device: {d.metadata['hardware'] ?? 'software-defined'} (seed {d.metadata['sim.seed'] ?? '?'}, environment {d.metadata['sim.environment'] ?? '?'}{d.metadata['sim.mesh'] ? `, geometry ${d.metadata['sim.mesh']}` : ''}).
            </div>
          )}

          <div className="devs-section">Capabilities and telemetry</div>
          <table className="kvt" aria-label="Capabilities">
            <tbody>
              {d.capabilities.map((c) => {
                const t = v.rates.get(c.topic);
                return (
                  <tr key={c.topic}>
                    <td className="mono">{c.name}</td>
                    <td className="dim">
                      {c.kind} · {c.schema}
                    </td>
                    <td className="mono num">
                      {t ? t.actualHz.toFixed(1) : '—'} / {c.rate_hz} Hz
                    </td>
                    <td className={`st st-tele-${t?.status.level ?? 'warn'}`} aria-label={`${c.name} telemetry`}>
                      {!t || t.eventsInWindow < 2 ? 'no data' : t.stale ? 'stale' : t.status.level === 'ok' ? 'streaming' : 'rate off nominal'}
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>

          {v.deviceStatus && (
            <>
              <div className="devs-section">Reported by the device</div>
              <table className="kvt" aria-label="Device status">
                <tbody>
                  <tr>
                    <td>Mode</td>
                    <td className="mono">{v.deviceStatus.mode}</td>
                  </tr>
                  <tr>
                    <td>Active faults</td>
                    <td className="mono">{v.deviceStatus.faults_active || 'none'}</td>
                  </tr>
                  {sensorStatus.map(([name, val]) => (
                    <tr key={name}>
                      <td>{name}</td>
                      <td className={`mono ${val === 'ok' ? 'hl-ok' : 'hl-warning'}`}>
                        {val} · {v.deviceStatus?.[`${name}.emitted`] ?? '0'} sent, {v.deviceStatus?.[`${name}.suppressed`] ?? '0'} suppressed, {v.deviceStatus?.[`${name}.lost`] ?? '0'} lost
                      </td>
                    </tr>
                  ))}
                  <tr>
                    <td>Restarts / reconnects</td>
                    <td className="mono">
                      {v.deviceStatus.restarts} / {v.deviceStatus.reconnects}
                    </td>
                  </tr>
                  <tr>
                    <td>Simulation time</td>
                    <td className="mono">{Number(v.deviceStatus.sim_time_s).toFixed(1)} s (x{v.deviceStatus.time_scale})</td>
                  </tr>
                </tbody>
              </table>
            </>
          )}

          <div className="devs-section">Control</div>
          <div className="diag-actions" aria-label="Device control">
            <button disabled={locked || d.state !== 'active'} title={lockHint} onClick={() => void run('start', commands?.send(d.id, 'start'))}>
              Start
            </button>
            <button disabled={locked || d.state !== 'active'} title={lockHint} onClick={() => void run('stop', commands?.send(d.id, 'stop'))}>
              Stop
            </button>
            <button disabled={locked || (d.state !== 'active' && d.state !== 'faulted')} title={lockHint} onClick={() => void run('restart', commands?.send(d.id, 'restart'))}>
              Restart
            </button>
            <button disabled={locked || d.state !== 'faulted'} title={lockHint} onClick={() => void run('reconnect', commands?.send(d.id, 'reconnect'))}>
              Reconnect
            </button>
            {!confirmRemove ? (
              <button disabled={locked} title={lockHint} onClick={() => setConfirmRemove(true)}>
                Remove…
              </button>
            ) : (
              <>
                <button
                  className="danger"
                  onClick={() => {
                    setConfirmRemove(false);
                    void run(`remove ${d.id}`, commands?.removeDevice?.(d.id));
                  }}
                >
                  Confirm remove
                </button>
                <button onClick={() => setConfirmRemove(false)}>Keep</button>
              </>
            )}
          </div>

          {isVirtual(d) && (
            <>
              <div className="devs-section">Fault injection (simulated)</div>
              <div className="devs-fault" aria-label="Fault injection">
                <select aria-label="Fault kind" value={fault.kind} onChange={(e) => setFault({ ...fault, kind: e.target.value, param: '' })}>
                  {applicableFaults.map((k) => (
                    <option key={k.kind} value={k.kind}>
                      {k.label}
                    </option>
                  ))}
                </select>
                <select aria-label="Fault target" value={fault.target} onChange={(e) => setFault({ ...fault, target: e.target.value })}>
                  <option value="">all sensors</option>
                  {sensors.map((c) => (
                    <option key={c.name} value={c.name}>
                      {c.name}
                    </option>
                  ))}
                </select>
                <input aria-label="Fault seconds" value={fault.seconds} onChange={(e) => setFault({ ...fault, seconds: e.target.value })} size={4} title="duration in seconds" />
                {faultDef?.needs && <input aria-label="Fault parameter" value={fault.param} onChange={(e) => setFault({ ...fault, param: e.target.value })} size={6} placeholder={faultDef.needs} />}
                <button disabled={locked || d.state !== 'active'} title={lockHint} onClick={injectFault}>
                  Inject
                </button>
                <button disabled={locked || d.state !== 'active'} title={lockHint} onClick={() => void run('clear faults', commands?.send(d.id, 'clear_fault', { id: 'all' }))}>
                  Clear
                </button>
              </div>

              <div className="devs-section">Sensor configuration</div>
              <div className="devs-fault" aria-label="Sensor configuration">
                <select
                  aria-label="Config key"
                  value={edit.key}
                  onChange={(e) => setEdit({ key: e.target.value, value: d.config[e.target.value] ?? '' })}
                >
                  <option value="">choose a parameter…</option>
                  {editable.map((k) => (
                    <option key={k} value={k}>
                      {k}
                    </option>
                  ))}
                </select>
                <input aria-label="Config value" value={edit.value} onChange={(e) => setEdit({ ...edit, value: e.target.value })} size={14} />
                <button
                  disabled={locked || edit.key === '' || d.state !== 'active'}
                  title={lockHint ?? 'Applied atomically: a rejected value changes nothing'}
                  onClick={() => void run(`configure ${edit.key}`, commands?.send(d.id, 'configure', { [edit.key]: edit.value }))}
                >
                  Apply
                </button>
              </div>
            </>
          )}
        </div>
      )}
      <div className="diag-note" aria-live="polite">
        {result || (v.playback ? 'Playback: panels show the recording; device controls are disabled.' : 'Every device here is simulated unless marked otherwise by the server.')}
      </div>
    </div>
  );
}
