import { act, fireEvent, render, screen, within } from '@testing-library/react';
import { beforeEach, describe, expect, it, vi } from 'vitest';
import { TelemetryStore } from '../store/telemetryStore';
import { CommandContext, StoreContext, type CommandApi } from '../store/useStore';
import type { DeviceInfo } from '../store/types';
import { FLEET, msg, T0 } from '../test/fixtures';
import { CREATION_ONLY, DevicesPanel, deviceStatus, isVirtual, ogenLabel, parseConfigLines } from './DevicesPanel';

const virtual = (d: DeviceInfo, extra: Partial<DeviceInfo> = {}): DeviceInfo => ({
  ...d,
  metadata: { simulated: 'true', virtual: 'true', hardware: 'none: software-defined device, not physical hardware', 'sim.seed': '7', 'sim.environment': 'street' },
  config: { rate_hz: '10', seed: '7', environment: 'street', 'gps.noise_m': '0', 'imu.accel_noise': '0.2', 'flight.trajectory': 'circle', 'flight.speed_mps': '5' },
  capabilities: [...d.capabilities, { kind: 'status', name: 'status', schema: 'Generic', topic: `/${d.id}/status`, frame_id: 'device', rate_hz: 1 }],
  ...extra,
});

const statusMsg = (id: string, fields: Record<string, string | number>) =>
  msg({ topic: `/${id}/status`, schema: 'Generic', deviceId: id, frameId: 'device', timestampNs: T0, fields });

const PLAYBACK = { mode: 'playback', recording: null, playback: { session: 's1', epoch: 1, state: 'paused', position_ns: '0', start_ns: '0', end_ns: '0', speed: 1, error: '' } };

describe('DevicesPanel', () => {
  let store: TelemetryStore;
  let commands: { send: ReturnType<typeof vi.fn>; createDevice: ReturnType<typeof vi.fn>; removeDevice: ReturnType<typeof vi.fn> };
  const ok = async () => ({ ok: true, message: 'ok' });
  const mount = () =>
    render(
      <StoreContext.Provider value={store}>
        <CommandContext.Provider value={commands as unknown as CommandApi}>
          <DevicesPanel />
        </CommandContext.Provider>
      </StoreContext.Provider>,
    );
  const settle = async () => {
    await act(async () => {
      await Promise.resolve();
      store.flush();
    });
  };

  beforeEach(() => {
    store = new TelemetryStore(0, () => 0);
    store.setStatus({ phase: 'connected', detail: 'connected' });
    commands = { send: vi.fn(ok), createDevice: vi.fn(ok), removeDevice: vi.fn(ok) };
  });

  it('lists devices and says plainly which are virtual and which are not verified', () => {
    store.setDevices([virtual(FLEET[0]!), FLEET[1]!]);
    mount();
    const rows = within(screen.getByRole('listbox', { name: 'Devices' })).getAllByRole('option');
    expect(rows).toHaveLength(2);
    expect(within(rows[0]!).getByText('VIRTUAL')).toBeTruthy();
    expect(within(rows[1]!).getByText('UNVERIFIED')).toBeTruthy();
    expect(isVirtual(virtual(FLEET[0]!))).toBe(true);
    expect(isVirtual(FLEET[1]!)).toBe(false);
    expect(screen.getByText(/not physical hardware/)).toBeTruthy();
    expect(screen.getByText(/seed 7, environment street/)).toBeTruthy();
  });

  it('shows capabilities with measured telemetry state and what the device itself reports', () => {
    store.setDevices([virtual(FLEET[1]!)]);
    store.push(statusMsg('drone-1', { mode: 'orbit', faults_active: 'gps_loss:gps#1', 'gps.status': 'no_fix', 'gps.emitted': 12, 'gps.suppressed': 0, 'gps.lost': 2, 'imu.status': 'ok', restarts: 1, reconnects: 2, sim_time_s: 12.34, time_scale: 1 }));
    mount();
    const caps = screen.getByRole('table', { name: 'Capabilities' });
    expect(within(caps).getByText('gps')).toBeTruthy();
    expect(within(caps).getByText('imu')).toBeTruthy();
    expect(within(caps).getByText('status')).toBeTruthy();
    expect(screen.getByLabelText('gps telemetry').textContent).toBe('no data'); // nothing measured yet: never claimed to be streaming
    const status = screen.getByRole('table', { name: 'Device status' });
    expect(status.textContent).toContain('gps_loss:gps#1');
    expect(status.textContent).toContain('no_fix');
    expect(status.textContent).toContain('2 lost');
    expect(status.textContent).toContain('1 / 2');
    expect(deviceStatus(store, FLEET[1]!)).toBeNull(); // a device without a status topic reports nothing
  });

  it('sends the control commands for the selected device and shows the server answer', async () => {
    store.setDevices([virtual(FLEET[0]!), virtual(FLEET[1]!, { state: 'faulted' })]);
    mount();
    fireEvent.click(screen.getAllByRole('option')[0]!);
    const ctl = screen.getByLabelText('Device control');
    for (const [name, cmd] of [['Start', 'start'], ['Stop', 'stop'], ['Restart', 'restart']] as const) {
      fireEvent.click(within(ctl).getByRole('button', { name }));
      expect(commands.send).toHaveBeenLastCalledWith('rover-1', cmd);
    }
    expect((within(ctl).getByRole('button', { name: 'Reconnect' }) as HTMLButtonElement).disabled).toBe(true); // only for a faulted device
    await settle();
    expect(screen.getByText(/restart: ok/)).toBeTruthy();
    fireEvent.click(screen.getAllByRole('option')[1]!);
    const ctl2 = screen.getByLabelText('Device control');
    expect((within(ctl2).getByRole('button', { name: 'Stop' }) as HTMLButtonElement).disabled).toBe(true);
    fireEvent.click(within(ctl2).getByRole('button', { name: 'Reconnect' }));
    expect(commands.send).toHaveBeenLastCalledWith('drone-1', 'reconnect');
    commands.send.mockResolvedValueOnce({ ok: false, message: 'denied' });
    fireEvent.click(within(ctl2).getByRole('button', { name: 'Restart' }));
    await settle();
    expect(screen.getByText(/restart: refused — denied/)).toBeTruthy();
  });

  it('injects only faults that apply to the device, with the target and parameter the server expects', () => {
    store.setDevices([virtual(FLEET[1]!)]);
    mount();
    const kinds = Array.from((screen.getByLabelText('Fault kind') as HTMLSelectElement).options).map((o) => o.value);
    expect(kinds).toContain('gps_loss');
    expect(kinds).toContain('imu_failure');
    expect(kinds).not.toContain('lidar_interrupt'); // a drone has no LiDAR
    const targets = Array.from((screen.getByLabelText('Fault target') as HTMLSelectElement).options).map((o) => o.value);
    expect(targets).toEqual(['', 'gps', 'imu']); // the status channel is not a sensor
    fireEvent.change(screen.getByLabelText('Fault kind'), { target: { value: 'gps_loss' } });
    fireEvent.change(screen.getByLabelText('Fault seconds'), { target: { value: '3' } });
    fireEvent.click(screen.getByRole('button', { name: 'Inject' }));
    expect(commands.send).toHaveBeenLastCalledWith('drone-1', 'inject_fault', { kind: 'gps_loss', seconds: '3' });
    expect(screen.queryByLabelText('Fault parameter')).toBeNull();
    fireEvent.change(screen.getByLabelText('Fault kind'), { target: { value: 'telemetry_loss' } });
    fireEvent.change(screen.getByLabelText('Fault target'), { target: { value: 'imu' } });
    fireEvent.change(screen.getByLabelText('Fault parameter'), { target: { value: '0.5' } });
    fireEvent.click(screen.getByRole('button', { name: 'Inject' }));
    expect(commands.send).toHaveBeenLastCalledWith('drone-1', 'inject_fault', { kind: 'telemetry_loss', seconds: '3', target: 'imu', param: '0.5' });
    fireEvent.click(screen.getByRole('button', { name: 'Clear' }));
    expect(commands.send).toHaveBeenLastCalledWith('drone-1', 'clear_fault', { id: 'all' });
  });

  it('edits only runtime-changeable sensor parameters; creation-only ones are not offered', () => {
    store.setDevices([virtual(FLEET[1]!)]);
    mount();
    const keys = Array.from((screen.getByLabelText('Config key') as HTMLSelectElement).options).map((o) => o.value).filter(Boolean);
    expect(keys).toContain('gps.noise_m');
    expect(keys).toContain('flight.speed_mps');
    for (const k of CREATION_ONLY) expect(keys).not.toContain(k);
    expect((screen.getByRole('button', { name: 'Apply' }) as HTMLButtonElement).disabled).toBe(true); // nothing chosen yet
    fireEvent.change(screen.getByLabelText('Config key'), { target: { value: 'gps.noise_m' } });
    expect((screen.getByLabelText('Config value') as HTMLInputElement).value).toBe('0'); // starts from the current value
    fireEvent.change(screen.getByLabelText('Config value'), { target: { value: '2.5' } });
    fireEvent.click(screen.getByRole('button', { name: 'Apply' }));
    expect(commands.send).toHaveBeenLastCalledWith('drone-1', 'configure', { 'gps.noise_m': '2.5' });
  });

  it('creates a virtual device from the form, validating the config lines before sending anything', async () => {
    store.setDevices([virtual(FLEET[0]!)]);
    mount();
    fireEvent.click(screen.getByRole('button', { name: '+ Virtual device' }));
    const form = screen.getByRole('form', { name: 'Create virtual device' });
    expect((within(form).getByRole('button', { name: 'Create' }) as HTMLButtonElement).disabled).toBe(true); // an id is required
    fireEvent.change(within(form).getByLabelText('Device id'), { target: { value: 'rover-2' } });
    fireEvent.change(within(form).getByLabelText('Extra configuration'), { target: { value: 'not a pair' } });
    fireEvent.click(within(form).getByRole('button', { name: 'Create' }));
    await settle();
    expect(commands.createDevice).not.toHaveBeenCalled();
    expect(screen.getByText(/is not key=value/)).toBeTruthy();
    fireEvent.change(within(form).getByLabelText('Extra configuration'), { target: { value: 'lidar.rings=8\nlidar.range_max_m=40' } });
    fireEvent.change(within(form).getByLabelText('Seed'), { target: { value: '5' } });
    fireEvent.click(within(form).getByRole('button', { name: 'Create' }));
    await settle();
    expect(commands.createDevice).toHaveBeenCalledWith('rover-2', 'rover', { 'lidar.rings': '8', 'lidar.range_max_m': '40', seed: '5', environment: 'street' });
    expect(screen.queryByRole('form', { name: 'Create virtual device' })).toBeNull(); // closed after success
    // a server refusal keeps the form open and shows the reason
    commands.createDevice.mockResolvedValueOnce({ ok: false, message: 'config.value config.lidar.rings: must be an integer in [1, 512]' });
    fireEvent.click(screen.getByRole('button', { name: '+ Virtual device' }));
    fireEvent.change(screen.getByLabelText('Device id'), { target: { value: 'rover-3' } });
    fireEvent.click(screen.getByRole('button', { name: 'Create' }));
    await settle();
    expect(screen.getByText(/refused — config.value config.lidar.rings/)).toBeTruthy();
    expect(screen.getByRole('form', { name: 'Create virtual device' })).toBeTruthy();
  });

  it('asks for confirmation before removing a device', async () => {
    store.setDevices([virtual(FLEET[0]!)]);
    mount();
    fireEvent.click(screen.getByRole('button', { name: 'Remove…' }));
    expect(commands.removeDevice).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole('button', { name: 'Keep' }));
    expect(commands.removeDevice).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole('button', { name: 'Remove…' }));
    fireEvent.click(screen.getByRole('button', { name: 'Confirm remove' }));
    await settle();
    expect(commands.removeDevice).toHaveBeenCalledWith('rover-1');
  });

  it('is read-only during playback and offers no fault controls for devices not marked virtual', () => {
    store.setDevices([virtual(FLEET[0]!), FLEET[1]!]);
    store.applyServerState(PLAYBACK as never);
    mount();
    for (const name of ['Start', 'Stop', 'Restart']) expect((screen.getByRole('button', { name }) as HTMLButtonElement).disabled).toBe(true);
    expect((screen.getByRole('button', { name: '+ Virtual device' }) as HTMLButtonElement).disabled).toBe(true);
    expect(screen.getByText(/Playback: panels show the recording/)).toBeTruthy();
    fireEvent.click(screen.getAllByRole('option')[1]!); // not virtual
    expect(screen.queryByLabelText('Fault injection')).toBeNull();
    expect(screen.queryByLabelText('Sensor configuration')).toBeNull();
  });

  it('explains a disconnected state instead of showing nothing', () => {
    store.setStatus({ phase: 'disconnected', detail: 'not connected' });
    mount();
    expect(screen.getByText(/Not connected/)).toBeTruthy();
  });

  it('offers the geometry the server lists, sends it as environment.mesh, and says what OGEN is without implying it runs', async () => {
    const listing = {
      meshes: [
        { name: 'wall', origin: 'ogen-cad-document', unit: 'mm', frame: 'z-up', document: 'pai:cad.create:wall:abc', hash: 'f'.repeat(64), bytes: 7684 },
        { name: 'kerb', origin: 'external-stl', unit: 'm', frame: 'y-up', document: '', hash: 'e'.repeat(64), bytes: 700 },
      ],
      ogen: { state: 'available' as const, detail: 'executable present', engine: '1.1.0', calls_ok: 0, calls_failed: 1 },
    };
    const listGeometry = vi.fn(async () => listing);
    (commands as unknown as { listGeometry: typeof listGeometry }).listGeometry = listGeometry;
    store.setDevices([virtual(FLEET[0]!)]);
    mount();
    fireEvent.click(screen.getByRole('button', { name: '+ Virtual device' }));
    await settle();
    expect(listGeometry).toHaveBeenCalledTimes(1);
    const form = screen.getByRole('form', { name: 'Create virtual device' });
    const options = Array.from((within(form).getByLabelText('Environment geometry') as HTMLSelectElement).options).map((o) => o.textContent);
    expect(options).toEqual(['none', 'wall (mm z-up, from OGEN)', 'kerb (m y-up)']);   // each entry says what unit and frame it declares
    expect(within(form).getByRole('status', { name: 'OGEN status' }).textContent).toBe('OGEN: executable present, not running · 1.1.0 · 1 failed');
    expect((within(form).getByLabelText('Mesh offset') as HTMLInputElement).disabled).toBe(true); // nothing chosen yet
    fireEvent.change(within(form).getByLabelText('Device id'), { target: { value: 'rover-g' } });
    fireEvent.change(within(form).getByLabelText('Environment geometry'), { target: { value: 'wall' } });
    expect((within(form).getByLabelText('Environment') as HTMLSelectElement).value).toBe('empty'); // the street would hide the imported geometry
    fireEvent.change(within(form).getByLabelText('Mesh offset'), { target: { value: '1,2,0' } });
    fireEvent.click(within(form).getByRole('button', { name: 'Create' }));
    await settle();
    expect(commands.createDevice).toHaveBeenLastCalledWith('rover-g', 'rover', { environment: 'empty', 'environment.mesh': 'wall', 'environment.mesh_offset': '1,2,0' });
    delete (commands as unknown as { listGeometry?: unknown }).listGeometry;
  });

  it('labels every OGEN state in plain words, and shows the geometry of a device', () => {
    for (const [state, text] of [['not-configured', 'not configured (optional)'], ['unavailable', 'unavailable'], ['available', 'executable present, not running'], ['busy', 'building a part'], ['failed', 'last call failed']] as const)
      expect(ogenLabel(state)).toBe(text);
    store.setDevices([virtual(FLEET[0]!, { metadata: { virtual: 'true', 'sim.seed': '1', 'sim.environment': 'empty', 'sim.mesh': 'wall' } })]);
    mount();
    expect(screen.getByText(/geometry wall/)).toBeTruthy();
  });

  it('parses config lines strictly', () => {
    expect(parseConfigLines('a=1\n\n b = 2 \nc=x=y')).toEqual({ a: '1', b: '2', c: 'x=y' });
    expect(() => parseConfigLines('novalue')).toThrow(/not key=value/);
    expect(() => parseConfigLines('=3')).toThrow();
    expect(() => parseConfigLines('a=1\na=2')).toThrow(/duplicate/);
    expect(parseConfigLines('')).toEqual({});
  });
});
