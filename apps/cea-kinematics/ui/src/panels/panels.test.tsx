import { act, fireEvent, render, screen, within } from '@testing-library/react';
import type { ReactNode } from 'react';
import { beforeEach, describe, expect, it, vi } from 'vitest';
import { TelemetryStore } from '../store/telemetryStore';
import { CommandContext, StoreContext, type CommandApi } from '../store/useStore';
import { cloud, FLEET, gps, imu, msg, poseStatus, T0, triangleMesh } from '../test/fixtures';
import { transformPoint } from '../lib/mesh';
import { DiagnosticsPanel, deviceAlerts, topicStats } from './DiagnosticsPanel';
import { InspectorPanel, formatField, hexPreview, messageToJson, messageTree } from './InspectorPanel';
import { MapPanel } from './MapPanel';
import { PlotPanel } from './PlotPanel';
import { ThreeDPanel } from './ThreeDPanel';
import { PlaybackBar, formatSeconds, sliderValue } from '../components/PlaybackBar';

// --- mocks for browser-only engines (jsdom has neither WebGL nor canvas) ---------------------
const plots: { data: unknown[]; opts: { series: { label?: string }[] } }[] = [];
vi.mock('uplot', () => ({
  default: class {
    data: unknown[] = [];
    opts: { series: { label?: string }[] };
    constructor(opts: { series: { label?: string }[] }) {
      this.opts = opts;
      plots.push(this);
    }
    setData(d: unknown[]) {
      this.data = d;
    }
    setSize() {}
    destroy() {}
  },
}));
vi.mock('uplot/dist/uPlot.min.css', () => ({}));

const scene = vi.hoisted(() => ({ failing: false, instances: [] as { setPointCloud: ReturnType<typeof vi.fn>; setDrone: ReturnType<typeof vi.fn>; setEnvironment: ReturnType<typeof vi.fn>; apply: ReturnType<typeof vi.fn>; dispose: ReturnType<typeof vi.fn> }[] }));
vi.mock('../lib/scene3d', () => ({
  DEFAULT_SETTINGS: { pointSize: 2, colorMode: 'shaded', showGrid: false, showAxes: false, showTrail: false },
  SceneController: class {
    setPointCloud = vi.fn();
    setDrone = vi.fn();
    setEnvironment = vi.fn();
    apply = vi.fn();
    recolor = vi.fn();
    resetView = vi.fn();
    dispose = vi.fn();
    constructor() {
      if (scene.failing) throw new Error('WebGL not supported');
      scene.instances.push(this);
    }
  },
}));

let t = 0;
let store: TelemetryStore;
const commands: CommandApi = { send: vi.fn(async () => ({ ok: true, message: 'ok' })) };
const wrap = (ui: ReactNode) => (
  <StoreContext.Provider value={store}>
    <CommandContext.Provider value={commands}>{ui}</CommandContext.Provider>
  </StoreContext.Provider>
);
const press = (el: Element) => {
  fireEvent.click(el);
  act(() => store.flush());
};
const fill = (n = 20) => {
  store.setDevices(FLEET);
  for (let i = 0; i < n; i++) {
    store.push(cloud(i));
    store.push(gps(i, 12.9716 + i * 1e-5, 77.5946 + i * 1e-5));
    store.push(imu(i));
  }
  act(() => store.flush());
};

beforeEach(() => {
  t = 0;
  store = new TelemetryStore(0, () => t);
  plots.length = 0;
  scene.failing = false;
  scene.instances.length = 0;
  vi.mocked(commands.send).mockClear();
});

describe('DiagnosticsPanel', () => {
  it('shows a dense status table for the selected topic, measured from what arrived', () => {
    fill();
    render(wrap(<DiagnosticsPanel />));
    const table = screen.getByLabelText('Topic diagnostics');
    for (const key of ['Events in window', 'Events since startup', 'Actual frequency (Hz)', 'Target frequency (Hz)', 'Minimum acceptable frequency (Hz)', 'Latest receive delay (s)', 'Late update count', 'Time since last message', 'Schema', 'Data source'])
      expect(within(table).getByText(key)).toBeTruthy();
    expect(within(table).getByText('simulated')).toBeTruthy();
    expect(within(table).getByText('PointCloud')).toBeTruthy(); // first topic is the rover LiDAR
    const tree = screen.getByRole('tree', { name: 'Devices' });
    // device -> topic hierarchy: each device row, then its topics with actual / nominal rate
    expect(within(screen.getByLabelText('Device rover-1')).getByText('active')).toBeTruthy();
    expect(within(screen.getByLabelText('Device drone-1')).getByText('quadcopter')).toBeTruthy();
    expect(within(tree).getAllByRole('treeitem', { name: /\/drone-1\// })).toHaveLength(2);
    fireEvent.click(within(tree).getByRole('treeitem', { name: /\/drone-1\/gps/ }));
    expect(within(screen.getByLabelText('Topic diagnostics')).getByText('GpsFix')).toBeTruthy();
  });

  it('computes real statistics: counts, window, frequency and delays', () => {
    for (let i = 0; i < 11; i++) store.push(msg({ topic: '/t', schema: 'Scalar', deviceId: 'd', timestampNs: T0 + BigInt(i) * 100_000_000n, receiveNs: T0 + BigInt(i) * 100_000_000n + 5_000_000n, fields: { value: 1 } }));
    const s = topicStats(store, '/t', 10, true);
    expect(s.eventsInWindow).toBe(11);
    expect(s.eventsSinceStartup).toBe(11);
    expect(s.windowS).toBeCloseTo(1.0, 9);
    expect(s.actualHz).toBeCloseTo(10, 9);
    expect(s.earliestDelayS).toBeCloseTo(0.005, 9);
    expect(s.latestDelayS).toBeCloseTo(0.005, 9);
    expect(s.lateUpdates).toBe(0);
    expect(s.minHz).toBeCloseTo(9, 9);
    expect(s.maxHz).toBeCloseTo(11, 9);
    expect(s.status.level).toBe('ok');
  });

  it('classifies frequency too low / too high / stale / no data / late updates', () => {
    const feed = (topic: string, gapNs: bigint, n: number) => {
      for (let i = 0; i < n; i++) store.push(msg({ topic, schema: 'Scalar', timestampNs: T0 + BigInt(i) * gapNs, fields: { value: 1 } }));
    };
    feed('/slow', 200_000_000n, 11);
    feed('/fast', 50_000_000n, 11);
    expect(topicStats(store, '/slow', 10, true).status.text).toBe('Frequency too low.');
    expect(topicStats(store, '/fast', 10, true).status.text).toBe('Frequency too high.');
    expect(topicStats(store, '/slow', 10, true).lateUpdates).toBe(0); // gaps of exactly 2x the period are not late
    feed('/gappy', 100_000_000n, 3);
    store.push(msg({ topic: '/gappy', schema: 'Scalar', timestampNs: T0 + 1_000_000_000n, fields: { value: 1 } }));
    expect(topicStats(store, '/gappy', 10, true).lateUpdates).toBe(1);
    expect(topicStats(store, '/none', 10, true).status.text).toBe('No data received yet.');
    t += 10_000;
    const stale = topicStats(store, '/fast', 10, true);
    expect(stale.stale).toBe(true);
    expect(stale.status.level).toBe('bad');
    expect(topicStats(store, '/fast', 10, false).stale).toBe(false); // an inactive device is not "stale"
  });

  it('raises device alerts for faults and health problems', () => {
    const d = FLEET[1]!;
    expect(deviceAlerts(d)).toEqual([]);
    const faulted = { ...d, state: 'faulted', health: { level: 'error', message: 'poll failed', updated_ns: 0 } };
    expect(deviceAlerts(faulted).filter((a) => a.level === 'error')).toHaveLength(2);
    expect(deviceAlerts({ ...d, health: { level: 'warning', message: 'gps fix lost', updated_ns: 0 } })[0]!.level).toBe('warning');
  });

  it('fault-injection buttons send real commands and report the server decision', async () => {
    fill();
    vi.mocked(commands.send).mockResolvedValueOnce({ ok: false, message: 'denied by policy' });
    render(wrap(<DiagnosticsPanel />));
    fireEvent.click(screen.getByRole('treeitem', { name: /\/drone-1\/gps/ }));
    await act(async () => fireEvent.click(screen.getByText('Inject GPS dropout (10 s)')));
    expect(commands.send).toHaveBeenCalledWith('drone-1', 'gps_dropout', { seconds: '10' });
    expect(screen.getByText(/refused — denied by policy/)).toBeTruthy();
  });

  it('enables Reconnect only for faulted devices and shows the error alert', async () => {
    store.setDevices([{ ...FLEET[0]!, state: 'faulted', health: { level: 'error', message: 'poll failed', updated_ns: 0 } }]);
    act(() => store.flush());
    render(wrap(<DiagnosticsPanel />));
    expect(screen.getAllByRole('alert').length).toBeGreaterThan(0);
    expect((screen.getByText('Reconnect') as HTMLButtonElement).disabled).toBe(false);
    expect((screen.getByText('Drop link') as HTMLButtonElement).disabled).toBe(true);
    await act(async () => fireEvent.click(screen.getByText('Reconnect')));
    expect(commands.send).toHaveBeenCalledWith('rover-1', 'reconnect', undefined);
  });

  it('shows why there is nothing to show', () => {
    store.setStatus({ phase: 'error', detail: 'cannot reach server' });
    act(() => store.flush());
    render(wrap(<DiagnosticsPanel />));
    expect(screen.getByText(/Not connected: cannot reach server/)).toBeTruthy();
  });
});

describe('InspectorPanel', () => {
  it('shows the topic bar, summary line and an expandable message tree with typed values', () => {
    fill();
    render(wrap(<InspectorPanel />));
    fireEvent.change(screen.getByLabelText('Topic'), { target: { value: '/drone-1/gps' } });
    const tree = screen.getByRole('tree');
    expect(within(tree).getByText('header')).toBeTruthy();
    expect(within(tree).getByText('seq')).toBeTruthy(); // header is expanded by default
    expect(within(tree).getByText('latitude_deg')).toBeTruthy();
    expect(within(tree).queryByText('device')).toBeNull(); // stamp is collapsed
    fireEvent.click(screen.getByLabelText('Expand stamp'));
    expect(within(tree).getByText('device')).toBeTruthy();
    expect(within(tree).getByText('receive')).toBeTruthy();
    fireEvent.click(screen.getByLabelText('Collapse stamp'));
    expect(within(tree).queryByText('device')).toBeNull();
    fireEvent.click(screen.getByLabelText('Collapse header'));
    expect(within(tree).queryByText('seq')).toBeNull();
    expect(screen.getByText('GpsFix')).toBeTruthy();
    expect(screen.getByText('SIM')).toBeTruthy();
    expect(screen.getByLabelText('Copy message')).toBeTruthy();
  });

  it('colours keys, numbers and strings distinctly', () => {
    fill();
    const { container } = render(wrap(<InspectorPanel />));
    fireEvent.change(screen.getByLabelText('Topic'), { target: { value: '/rover-1/camera' } });
    expect(container.querySelectorAll('.tree .k').length).toBeGreaterThan(3);
    expect(container.querySelector('.tree .val.n')).toBeTruthy(); // numbers
    expect(container.querySelector('.tree .val.s')).toBeTruthy(); // strings (e.g. uri, frame_id)
  });

  it('shows blob size and a hex preview for binary payloads, and steps through messages', () => {
    fill();
    render(wrap(<InspectorPanel />));
    fireEvent.change(screen.getByLabelText('Topic'), { target: { value: '/rover-1/lidar' } });
    expect(screen.getByText('[] 96 bytes')).toBeTruthy();
    fireEvent.click(screen.getByLabelText('Expand blob'));
    expect(screen.getByText('preview')).toBeTruthy();
    const before = store.cursorNs();
    press(screen.getByLabelText('Previous message'));
    expect(store.mode).toBe('paused');
    expect(store.cursorNs()).toBe(before! - 100_000_000n);
  });

  it('copies the message as JSON', async () => {
    fill();
    const writeText = vi.fn(async (_s: string) => undefined);
    Object.defineProperty(navigator, 'clipboard', { value: { writeText }, configurable: true });
    render(wrap(<InspectorPanel />));
    await act(async () => fireEvent.click(screen.getByLabelText('Copy message')));
    expect(writeText).toHaveBeenCalledTimes(1);
    expect(JSON.parse(writeText.mock.calls[0]![0]).schema).toBeTruthy();
  });

  it('formats values readably and builds the tree structure', () => {
    expect(formatField(null)).toBe('null');
    expect(formatField('x')).toBe('"x"');
    expect(formatField(3n)).toBe('3n');
    expect(formatField(12.5)).toBe('12.5');
    expect(hexPreview(Uint8Array.from([0, 255, 16]))).toBe('00 ff 10');
    expect(hexPreview(new Uint8Array(100), 4)).toContain('+96 bytes');
    const j = JSON.parse(messageToJson(cloud(0, 2)));
    expect(j.timestamp_ns).toBe(T0.toString());
    expect(j.blob.bytes).toBe(24);
    const tree = messageTree(cloud(0, 2));
    expect(tree.map((n) => n.key)).toEqual(['header', 'point_count', 'point_stride', 'metadata', 'blob']);
    expect(tree[0]!.kind).toBe('obj');
  });

  it('has an empty state with no topics', () => {
    render(wrap(<InspectorPanel />));
    expect(screen.getByText(/No topics yet/)).toBeTruthy();
  });
});

describe('MapPanel', () => {
  it('shows coordinates, trajectory length and clearly labels simulated positioning', () => {
    fill();
    render(wrap(<MapPanel />));
    expect(screen.getByLabelText('GPS trajectory')).toBeTruthy();
    expect(screen.getByText('20 fixes')).toBeTruthy();
    expect(screen.getByText(/SIMULATED positioning/)).toBeTruthy();
    expect(screen.getByText(/12\.9\d+° N, 77\.5\d+° E/)).toBeTruthy();
    expect(screen.getByText(/no map tiles/)).toBeTruthy();
  });
  it('limits the trajectory to the playback cursor and flags a lost fix', () => {
    fill();
    store.push(gps(21, 12.9716, 77.5946, 0));
    act(() => store.flush());
    const { rerender } = render(wrap(<MapPanel />));
    expect(screen.getByText('NO FIX')).toBeTruthy();
    act(() => store.seek(T0 + 500_000_000n));
    rerender(wrap(<MapPanel />));
    expect(screen.getByText('6 fixes')).toBeTruthy();
    expect(screen.queryByText('NO FIX')).toBeNull();
  });
  it('has an empty state without a GPS device', () => {
    store.setDevices([FLEET[0]!]);
    act(() => store.flush());
    render(wrap(<MapPanel />));
    expect(screen.getByText(/No device advertises a GPS/)).toBeTruthy();
  });
});

describe('PlotPanel', () => {
  it('seeds default IMU series once, then adds, plots and removes series; data reaches the chart', () => {
    fill();
    render(wrap(<PlotPanel />));
    expect(screen.getByText('y: /drone-1/imu.ax')).toBeTruthy(); // default series
    fireEvent.change(screen.getByLabelText('Series topic'), { target: { value: '/drone-1/imu' } });
    fireEvent.change(screen.getByLabelText('Add series field'), { target: { value: 'ax' } }); // duplicate: ignored
    fireEvent.change(screen.getByLabelText('Add series field'), { target: { value: 'gx' } });
    const chart = plots.at(-1)!;
    expect(chart.opts.series.map((s) => s.label)).toEqual([undefined, '/drone-1/imu.ax', '/drone-1/imu.ay', '/drone-1/imu.az', '/drone-1/imu.gx']);
    const [x, ax, , az] = chart.data as [number[], (number | null)[], (number | null)[], (number | null)[]];
    expect(x).toHaveLength(20);
    expect(ax[19]).toBe(19);
    expect(az.every((v) => v === 9.81)).toBe(true);
    expect((screen.getByLabelText('Series legend').textContent ?? '')).toContain('receive time');
    for (const f of ['ax', 'ay', 'az', 'gx']) fireEvent.click(screen.getByLabelText(`Remove /drone-1/imu:${f}`));
    expect(screen.getByText(/Hover the panel and add/)).toBeTruthy(); // not re-seeded after the user cleared it
  });
  it('updates as new samples stream in', () => {
    fill();
    render(wrap(<PlotPanel />));
    const chart = plots.at(-1)!;
    const before = (chart.data[0] as number[]).length;
    act(() => {
      store.push(imu(20));
      store.push(imu(21));
      store.flush();
    });
    expect((chart.data[0] as number[]).length).toBe(before + 2);
  });
  it('creates the chart when telemetry arrives after a saved series set was restored', () => {
    // regression: the host element did not exist at mount, so the chart was never created
    const node = { getConfig: () => ({ series: [{ topic: '/drone-1/imu', field: 'ax' }], seeded: true, windowS: 30, addTopic: '' }), getModel: () => ({ doAction() {} }), getId: () => 'n' };
    render(wrap(<PlotPanel node={node as never} />));
    expect(plots).toHaveLength(0);
    act(() => { store.setDevices(FLEET); for (let i = 0; i < 5; i++) store.push(imu(i)); store.flush(); });
    expect(plots).toHaveLength(1);
    expect((plots[0]!.data[1] as number[]).length).toBe(5);
  });
  it('shows an empty state before any telemetry', () => {
    render(wrap(<PlotPanel />));
    expect(screen.getByText(/No numeric telemetry/)).toBeTruthy();
  });
});

describe('ThreeDPanel', () => {
  it('feeds the LiDAR cloud and the drone track to the scene and disposes it on unmount', () => {
    fill();
    const { unmount } = render(wrap(<ThreeDPanel />));
    const sc = scene.instances[0]!;
    const cloud = sc.setPointCloud.mock.calls.at(-1)![0] as { xyz: Float32Array; intensity: Float32Array | null };
    expect(cloud.xyz).toHaveLength(24);
    expect(cloud.xyz[3]).toBeCloseTo(Math.cos(1), 5);
    expect(cloud.intensity).toBeNull(); // the fixture is an xyz-only cloud
    const path = sc.setDrone.mock.calls.at(-1)![0] as { x: number }[];
    expect(path).toHaveLength(20);
    expect(screen.getByText(/8 pts/)).toBeTruthy();
    expect(screen.queryByLabelText('Display settings')).toBeNull();
    fireEvent.click(screen.getByLabelText('Layers and display settings'));
    expect(screen.getByLabelText('Colour mode')).toBeTruthy();
    expect(sc.apply).toHaveBeenLastCalledWith(expect.objectContaining({ showGrid: false, showAxes: false, showTrail: false, pointSize: 2, colorMode: 'shaded' }));
    unmount();
    expect(sc.dispose).toHaveBeenCalledTimes(1);
  });
  it("draws the environment mesh of the device whose cloud is shown, placed by that device's pose, and can hide it", () => {
    fill();
    store.push(triangleMesh('rover-1', 'c'.repeat(64), 'wall'));
    store.push(poseStatus('rover-1', 5, 2, Math.PI / 2));
    store.push(triangleMesh('drone-1', 'd'.repeat(64), 'not-mine')); // another device's geometry is never drawn with this cloud
    act(() => store.flush());
    render(wrap(<ThreeDPanel />));
    const sc = scene.instances[0]!;
    const [meshes, matrix] = sc.setEnvironment.mock.calls.at(-1)! as [{ key: string; triangles: number }[], number[]];
    expect(meshes).toHaveLength(1);
    expect(meshes[0]!.key).toBe('c'.repeat(64));
    expect(meshes[0]!.triangles).toBe(2);
    // the transform is the pose's inverse: the rover's own position lands at the sensor origin, a wall 10 m north of it is 10 m ahead
    const origin = transformPoint(matrix, [5, 2, 1.8]);
    expect(origin[0]).toBeCloseTo(0, 6);
    expect(origin[1]).toBeCloseTo(0, 6);
    expect(origin[2]).toBeCloseTo(0, 6);
    expect(transformPoint(matrix, [5, 12, 1.8])[0]).toBeCloseTo(10, 6);
    expect(screen.getByText(/environment: wall, 2 triangles/)).toBeTruthy();
    fireEvent.click(screen.getByLabelText('Layers and display settings'));
    const toggle = screen.getByLabelText('Environment geometry') as HTMLInputElement;
    expect(toggle.checked).toBe(true);
    fireEvent.click(toggle);
    expect(sc.apply).toHaveBeenLastCalledWith(expect.objectContaining({ showEnvironment: false }));
    expect(screen.queryByText(/environment: wall/)).toBeNull();
  });
  it('draws no environment when the device has none, and ignores a malformed mesh message', () => {
    fill();
    render(wrap(<ThreeDPanel />));
    expect(scene.instances[0]!.setEnvironment.mock.calls.at(-1)![0]).toEqual([]);
    const broken = triangleMesh('rover-1', 'e'.repeat(64));
    store.push({ ...broken, blob: broken.blob!.slice(0, 10) });
    act(() => store.flush());
    expect(scene.instances[0]!.setEnvironment.mock.calls.at(-1)![0]).toEqual([]);
    expect(screen.queryByText(/environment:/)).toBeNull();
  });
  it('degrades to a message when WebGL is unavailable', () => {
    scene.failing = true;
    fill();
    render(wrap(<ThreeDPanel />));
    expect(screen.getByText(/WebGL could not start/)).toBeTruthy();
  });
  it('does not fabricate data before any arrives', () => {
    render(wrap(<ThreeDPanel />));
    expect(screen.getByText(/No point cloud received yet/)).toBeTruthy();
    expect(scene.instances[0]!.setPointCloud).toHaveBeenLastCalledWith(null);
  });
});

describe('PlaybackBar', () => {
  it('disables transport controls until data exists', () => {
    render(wrap(<PlaybackBar />));
    expect((screen.getByLabelText('Seek') as HTMLInputElement).disabled).toBe(true);
    expect((screen.getByLabelText('Pause') as HTMLButtonElement).disabled).toBe(true);
    expect((screen.getByLabelText('Previous message') as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByLabelText('Seek').getAttribute('title')).toMatch(/not a recording/);
  });

  it('has the reference controls: time basis, speed, loop, play, seek, time, TOD, step', () => {
    fill(50);
    render(wrap(<PlaybackBar />));
    expect((screen.getByLabelText('Time basis') as HTMLSelectElement).value).toBe('receive');
    expect(screen.getByLabelText('Playback speed')).toBeTruthy();
    expect(screen.getByLabelText('Loop')).toBeTruthy();
    expect(screen.getByLabelText('Cursor time').textContent).toMatch(/\d+:\d\d:\d\d\.\d{3} (AM|PM)/);
    fireEvent.change(screen.getByLabelText('Time format'), { target: { value: 'SEC' } });
    expect(screen.getByLabelText('Cursor time').textContent).toMatch(/^[\d.]+ s$/);
  });

  it('pauses, seeks, steps by message, changes speed, loops and returns to live', () => {
    fill(50);
    render(wrap(<PlaybackBar />));
    press(screen.getByLabelText('Pause'));
    expect(store.mode).toBe('paused');
    fireEvent.change(screen.getByLabelText('Seek'), { target: { value: '500' } });
    act(() => store.flush());
    const mid = store.cursorNs()!;
    expect(mid).toBeGreaterThan(store.tailNs()!);
    expect(mid).toBeLessThan(store.headNs()!);
    press(screen.getByLabelText('Previous message'));
    expect(store.cursorNs()!).toBeLessThan(mid);
    press(screen.getByLabelText('Next message'));
    expect(store.cursorNs()).toBeGreaterThan(store.tailNs()!);
    fireEvent.change(screen.getByLabelText('Playback speed'), { target: { value: '4' } });
    act(() => store.flush());
    expect(store.speed).toBe(4);
    press(screen.getByLabelText('Loop'));
    expect(store.loop).toBe(true);
    press(screen.getByLabelText('Play'));
    expect(store.mode).toBe('playing');
    press(screen.getByText('LIVE'));
    expect(store.mode).toBe('live');
  });

  it('switches the timeline between receive and device time', () => {
    for (let i = 0; i < 5; i++) store.push(msg({ topic: '/t', schema: 'Scalar', timestampNs: T0 + BigInt(i) * 1_000_000_000n, receiveNs: T0 + 50n * 1_000_000_000n + BigInt(i) * 1_000_000_000n, fields: { value: i } }));
    render(wrap(<PlaybackBar />));
    expect(store.headNs()).toBe(T0 + 54n * 1_000_000_000n);
    fireEvent.change(screen.getByLabelText('Time basis'), { target: { value: 'device' } });
    act(() => store.flush());
    expect(store.basis).toBe('device');
    expect(store.headNs()).toBe(T0 + 4n * 1_000_000_000n);
    expect(store.mode).toBe('live');
  });

  it('maps the cursor to the slider range and formats seconds', () => {
    expect(sliderValue(null, null, null)).toBe(1000);
    expect(sliderValue(5n, 0n, 10n)).toBe(500);
    expect(sliderValue(5n, 5n, 5n)).toBe(1000);
    expect(formatSeconds(2_500_000_000n, 0n)).toBe('2.500 s');
    expect(formatSeconds(null, 0n)).toBe('—');
  });
});
