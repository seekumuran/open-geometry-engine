import { act, fireEvent, render, screen } from '@testing-library/react';
import { Actions, Model } from 'flexlayout-react';
import { describe, expect, it, vi } from 'vitest';
import { App, readHandoff, safeUrl } from '../App';
import { validateUrl } from '../components/ConnectDialog';
import { Toolbar } from '../components/Toolbar';
import { TelemetryStore } from '../store/telemetryStore';
import { StoreContext } from '../store/useStore';
import { DEFAULT_LAYOUT, findPanel, isValidLayout, isVisible, LAYOUT_STORAGE_KEY, loadModel, saveModel, togglePanel } from './layout';
import { PANEL_IDS } from './panels';
import { Workspace } from './Workspace';

vi.mock('uplot', () => ({ default: class { setData() {} setSize() {} destroy() {} } }));
vi.mock('uplot/dist/uPlot.min.css', () => ({}));
vi.mock('../lib/scene3d', () => ({
  DEFAULT_SETTINGS: { pointSize: 2, colorMode: 'shaded', showGrid: false, showAxes: false, showTrail: false },
  SceneController: class { setPointCloud() {} setDrone() {} apply() {} recolor() {} resetView() {} dispose() {} },
}));

const memStorage = () => {
  const m = new Map<string, string>();
  return { getItem: (k: string) => m.get(k) ?? null, setItem: (k: string, v: string) => void m.set(k, v), m };
};

describe('layout model', () => {
  it('the default layout has the four panels (no camera, no map), no tab strips, and is valid', () => {
    const model = Model.fromJson(DEFAULT_LAYOUT);
    for (const id of PANEL_IDS) expect(isVisible(model, id)).toBe(id !== 'map' && id !== 'devices' && id !== 'intelligence'); // map, devices and intelligence are optional, available from the Panels menu
    expect(isValidLayout(DEFAULT_LAYOUT)).toBe(true);
    expect(JSON.stringify(DEFAULT_LAYOUT)).toContain('"tabSetEnableTabStrip":false');
  });

  it('has the target proportions: diagnostics | plot above, raw messages (37 %) | 3D (63 %) below', () => {
    const root = DEFAULT_LAYOUT.layout.children![0] as { children: { children: { weight: number }[] }[] };
    const [top, bottom] = root.children;
    expect(top!.children.map((c) => c.weight)).toEqual([50, 50]);
    expect(bottom!.children.map((c) => c.weight)).toEqual([37, 63]);
  });

  it('panels can be hidden and shown again', () => {
    const model = Model.fromJson(DEFAULT_LAYOUT);
    togglePanel(model, 'plot');
    expect(isVisible(model, 'plot')).toBe(false);
    togglePanel(model, 'plot');
    expect(isVisible(model, 'plot')).toBe(true);
    togglePanel(model, 'map'); // optional panel, absent by default
    expect(isVisible(model, 'map')).toBe(true);
    togglePanel(model, 'map');
    expect(isVisible(model, 'map')).toBe(false);
  });

  it('panel sizes can be changed and survive save/load', () => {
    const model = Model.fromJson(DEFAULT_LAYOUT);
    const tab = findPanel(model, '3d')!;
    const tabset = tab.getParent()!;
    const row = tabset.getParent()!;
    const siblings = row.getChildren();
    act(() => void model.doAction(Actions.adjustWeights(row.getId(), siblings.length === 2 ? [80, 20] : siblings.map(() => 100 / siblings.length))));
    const storage = memStorage();
    saveModel(model, storage);
    const restored = loadModel(storage);
    expect(JSON.stringify(restored.toJson())).toBe(JSON.stringify(model.toJson()));
    expect(JSON.stringify(restored.toJson())).not.toBe(JSON.stringify(Model.fromJson(DEFAULT_LAYOUT).toJson()));
  });

  it('falls back to the default for corrupt, foreign or unknown-panel layouts', () => {
    const norm = (m: Model) => JSON.stringify(m.toJson()).replace(/"id":"#[0-9a-f-]+"/g, '"id":"#"'); // runtime ids are random
    const def = norm(Model.fromJson(DEFAULT_LAYOUT));
    for (const bad of ['{not json', '{"layout": 5}', JSON.stringify({ global: {}, layout: { type: 'row', children: [{ type: 'tabset', children: [{ type: 'tab', component: 'evil', name: 'x' }] }] } })]) {
      const s = memStorage();
      s.m.set(LAYOUT_STORAGE_KEY, bad);
      expect(norm(loadModel(s))).toBe(def);
    }
    expect(norm(loadModel(null))).toBe(def);
    expect(isValidLayout(null)).toBe(false);
  });

  it('a layout saved by an earlier build that still contains the removed camera panel is discarded', () => {
    const legacy = JSON.stringify({ global: {}, layout: { type: 'row', children: [{ type: 'tabset', children: [{ type: 'tab', component: 'camera', name: 'Image' }] }] } });
    expect(isValidLayout(JSON.parse(legacy))).toBe(false);
    const s = memStorage();
    s.m.set(LAYOUT_STORAGE_KEY, legacy);
    expect(isVisible(loadModel(s), 'inspector')).toBe(true); // fell back to the default
    expect(LAYOUT_STORAGE_KEY.endsWith('.v3')).toBe(true); // and earlier keys are never read
  });

  it('survives a throwing storage', () => {
    const throwing = { getItem: () => { throw new Error('denied'); }, setItem: () => { throw new Error('quota'); } };
    expect(() => saveModel(Model.fromJson(DEFAULT_LAYOUT), throwing)).not.toThrow();
    expect(loadModel(throwing).getRoot()).toBeTruthy();
  });
});

describe('Workspace + Toolbar', () => {
  it('renders the four panels edge to edge (no tab strips)', () => {
    const store = new TelemetryStore(0);
    const { container } = render(<StoreContext.Provider value={store}><Workspace model={Model.fromJson(DEFAULT_LAYOUT)} /></StoreContext.Provider>);
    expect(container.querySelectorAll('.flexlayout__tabset')).toHaveLength(4);
    expect(container.querySelectorAll('.flexlayout__splitter').length).toBeGreaterThanOrEqual(3);
    expect(container.querySelector('.flexlayout__tabset_tabbar_outer')).toBeNull();
  });

  it('the Panels menu toggles visibility and Reset layout is offered', () => {
    const store = new TelemetryStore(0);
    const model = Model.fromJson(DEFAULT_LAYOUT);
    const reset = vi.fn();
    render(
      <StoreContext.Provider value={store}>
        <Toolbar model={model} version={0} onResetLayout={reset} onConnect={() => {}} onDisconnect={() => {}} />
      </StoreContext.Provider>,
    );
    fireEvent.click(screen.getByLabelText('Panels'));
    fireEvent.click(screen.getByRole('menuitemcheckbox', { name: 'Plot' }).querySelector('input')!);
    expect(isVisible(model, 'plot')).toBe(false);
    fireEvent.click(screen.getByLabelText('Panels'));
    fireEvent.click(screen.getByText('Reset layout'));
    expect(reset).toHaveBeenCalled();
  });

  it('shows connection state and data-source badges derived from the data', () => {
    const store = new TelemetryStore(0);
    store.setStatus({ phase: 'connected', detail: 'ok' });
    render(
      <StoreContext.Provider value={store}>
        <Toolbar model={Model.fromJson(DEFAULT_LAYOUT)} version={0} onResetLayout={() => {}} onConnect={() => {}} onDisconnect={() => {}} />
      </StoreContext.Provider>,
    );
    expect(screen.getByRole('status').textContent).toBe('connected');
    expect(screen.getByText('no data')).toBeTruthy();
    expect(screen.getByLabelText('Disconnect')).toBeTruthy();
  });
});

describe('connection helpers + App', () => {
  it('parses the token hand-off fragment', () => {
    expect(readHandoff('#token=abc&url=ws%3A%2F%2F127.0.0.1%3A9000%2F')).toEqual({ token: 'abc', url: 'ws://127.0.0.1:9000/' });
    expect(readHandoff('')).toEqual({});
  });
  it('never lets a link or storage point the client (and its token) at a non-loopback host', () => {
    expect(safeUrl('ws://127.0.0.1:9000/')).toBe('ws://127.0.0.1:9000/');
    expect(safeUrl('ws://evil.example/')).toBeUndefined();
    expect(safeUrl('wss://127.0.0.1/')).toBeUndefined();
    expect(safeUrl('javascript:alert(1)')).toBeUndefined();
    expect(safeUrl(undefined)).toBeUndefined();
    expect(safeUrl('')).toBeUndefined();
  });
  it('only accepts loopback ws:// URLs', () => {
    expect(validateUrl('ws://127.0.0.1:8765/')).toBeNull();
    expect(validateUrl('ws://localhost:1/')).toBeNull();
    expect(validateUrl('wss://127.0.0.1/')).not.toBeNull();
    expect(validateUrl('ws://evil.example/')).not.toBeNull();
    expect(validateUrl('nonsense')).not.toBeNull();
  });
  it('mounts without a token, asks for one, and the dialog validates input', () => {
    sessionStorage.clear();
    window.history.replaceState(null, '', '/');
    render(<App />);
    expect(screen.getByRole('dialog')).toBeTruthy();
    const connect = screen.getByText('Connect', { selector: 'button[type="submit"]' }) as HTMLButtonElement;
    expect(connect.disabled).toBe(true); // empty token
    fireEvent.change(screen.getByLabelText('Server URL'), { target: { value: 'ws://evil.example/' } });
    expect(screen.getByText(/Only 127.0.0.1/)).toBeTruthy();
    fireEvent.click(screen.getByText('Cancel'));
    expect(screen.queryByRole('dialog')).toBeNull();
  });
});
