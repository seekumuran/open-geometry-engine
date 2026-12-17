import { describe, expect, it, vi } from 'vitest';
import { BUFFER_CAPS, TelemetryStore, TRACK_CAP, atOrBefore } from './telemetryStore';
import { cloud, FLEET, gps, imu, T0 } from '../test/fixtures';

const mk = () => {
  let t = 0;
  const clock = () => t;
  const store = new TelemetryStore(0, clock);
  return { store, advance: (ms: number) => (t += ms) };
};

describe('TelemetryStore buffers', () => {
  it('bounds every topic ring buffer (point clouds tighter than scalars)', () => {
    const { store } = mk();
    for (let i = 0; i < 1000; i++) store.push(cloud(i, 3));
    const cap = BUFFER_CAPS['PointCloud'] as number;
    expect(store.buffer('/rover-1/lidar')!.messages.length).toBeLessThanOrEqual(cap + (cap >> 2));
    expect(store.buffer('/rover-1/lidar')!.total).toBe(1000);
    expect(store.buffer('/rover-1/lidar')!.messages.at(-1)!.timestampNs).toBe(T0 + 999n * 100_000_000n);
    for (let i = 0; i < 5000; i++) store.push(imu(i));
    expect(store.buffer('/drone-1/imu')!.messages.length).toBeLessThan(1600);
  });

  it('caps the GPS track and keeps the newest points', () => {
    const { store } = mk();
    for (let i = 0; i < TRACK_CAP + 2000; i++) store.push(gps(i));
    expect(store.track('drone-1').length).toBeLessThanOrEqual(TRACK_CAP + 500);
    expect(store.track('drone-1').at(-1)!.tNs).toBe(gps(TRACK_CAP + 1999).timestampNs);
  });

  it('ignores GPS messages without finite coordinates in the track', () => {
    const { store } = mk();
    const bad = gps(1);
    bad.fields['latitude_deg'] = NaN;
    store.push(bad);
    expect(store.track('drone-1')).toHaveLength(0);
  });

  it('computes rate and age from wall-clock arrivals', () => {
    const { store, advance } = mk();
    for (let i = 0; i < 10; i++) {
      store.push(imu(i));
      advance(100);
    }
    expect(store.rate('/drone-1/imu')).toBe(5); // 10 msgs within the last 2 s window / 2
    advance(5000);
    expect(store.rate('/drone-1/imu')).toBe(0);
    expect(store.ageMs('/drone-1/imu')).toBeGreaterThan(5000);
    expect(store.ageMs('/nope')).toBe(Infinity);
  });

  it('coalesces notifications and keeps a monotonic version', () => {
    vi.useFakeTimers();
    const store = new TelemetryStore(50);
    const fn = vi.fn();
    store.subscribe(fn);
    for (let i = 0; i < 100; i++) store.push(imu(i));
    expect(fn).not.toHaveBeenCalled();
    vi.advanceTimersByTime(60);
    expect(fn).toHaveBeenCalledTimes(1);
    expect(store.version).toBe(100);
    vi.useRealTimers();
  });
});

describe('atOrBefore / window', () => {
  it('finds the newest message at or before a time', () => {
    const msgs = [0, 1, 2, 3].map(imu);
    expect(atOrBefore(msgs, T0 - 1n)).toBeUndefined();
    expect(atOrBefore(msgs, T0)).toBe(msgs[0]);
    expect(atOrBefore(msgs, T0 + 250_000_000n)).toBe(msgs[2]);
    expect(atOrBefore(msgs, T0 + 10n ** 12n)).toBe(msgs[3]);
  });
  it('windows by inclusive bounds', () => {
    const { store } = mk();
    for (let i = 0; i < 10; i++) store.push(imu(i));
    expect(store.window('/drone-1/imu', T0 + 200_000_000n, T0 + 400_000_000n)).toHaveLength(3);
    expect(store.window('/missing', 0n, T0)).toEqual([]);
  });
});

describe('playback', () => {
  const filled = () => {
    const s = mk().store;
    for (let i = 0; i < 50; i++) s.push(imu(i)); // 4.9 s of data
    return s;
  };

  it('is live by default and follows the newest message', () => {
    const s = filled();
    expect(s.mode).toBe('live');
    expect(s.cursorNs()).toBe(s.headNs());
    expect(s.at('/drone-1/imu')!.sequence).toBe(s.buffer('/drone-1/imu')!.messages.at(-1)!.sequence);
  });

  it('pause freezes the cursor while new data keeps arriving', () => {
    const s = filled();
    s.pause();
    const frozen = s.cursorNs();
    s.push(imu(60));
    expect(s.mode).toBe('paused');
    expect(s.cursorNs()).toBe(frozen);
    expect(s.headNs()).toBeGreaterThan(frozen!);
  });

  it('seek clamps to the buffered range and pauses; step moves relative to the cursor', () => {
    const s = filled();
    s.seek(T0 - 10n ** 12n);
    expect(s.cursorNs()).toBe(s.tailNs());
    s.seek(T0 + 10n ** 15n);
    expect(s.cursorNs()).toBe(s.headNs());
    s.seek(T0 + 2_000_000_000n);
    s.step(-100_000_000n);
    expect(s.cursorNs()).toBe(T0 + 1_900_000_000n);
    expect(s.mode).toBe('paused');
  });

  it('plays at the chosen speed and returns to live at the head', () => {
    const s = filled();
    s.seek(T0 + 1_000_000_000n);
    s.setSpeed(2);
    s.play();
    expect(s.mode).toBe('playing');
    s.tick(500); // 0.5 s wall x 2 = 1 s of data
    expect(s.cursorNs()).toBe(T0 + 2_000_000_000n);
    s.tick(60_000);
    expect(s.mode).toBe('live');
    expect(s.cursorNs()).toBe(s.headNs());
  });

  it('play at the head is just live; invalid speeds are ignored; tick is a no-op unless playing', () => {
    const s = filled();
    s.pause();
    s.seek(s.headNs()!);
    s.play();
    expect(s.mode).toBe('live');
    s.setSpeed(0);
    s.setSpeed(Number.NaN);
    s.setSpeed(1000);
    expect(s.speed).toBe(1);
    s.tick(1000);
    expect(s.mode).toBe('live');
  });

  it('with no data nothing can pause or seek', () => {
    const s = mk().store;
    s.pause();
    s.seek(5n);
    expect(s.mode).toBe('live');
    expect(s.cursorNs()).toBeNull();
  });

  it('panels see the message at the cursor, not the newest', () => {
    const s = filled();
    s.seek(T0 + 1_000_000_000n);
    expect(s.at('/drone-1/imu')!.fields['ax']).toBe(10);
  });
});

describe('device removal', () => {
  it('drops the telemetry and GPS track of a device that is no longer listed, and keeps the others', () => {
    const { store } = mk();
    store.setDevices([...FLEET]);
    store.push(cloud(1, 3));
    store.push(gps(1));
    store.push(imu(1));
    expect(store.buffer('/drone-1/gps')).toBeDefined();
    expect(store.track('drone-1').length).toBe(1);
    store.setDevices(FLEET.filter((d) => d.id !== 'drone-1'));
    expect(store.buffer('/drone-1/gps')).toBeUndefined();
    expect(store.buffer('/drone-1/imu')).toBeUndefined();
    expect(store.track('drone-1')).toEqual([]);
    expect(store.buffer('/rover-1/lidar')).toBeDefined();
    store.setDevices([...FLEET]);                       // the same id re-created starts empty, never with stale data
    expect(store.buffer('/drone-1/gps')).toBeUndefined();
  });

  it('never prunes while a recording is being played: its devices need not exist live', () => {
    const { store } = mk();
    store.setDevices([...FLEET]);
    store.push(gps(1));
    store.applyServerState({ mode: 'playback', recording: null, playback: { session: 's1', epoch: 1, state: 'paused', position_ns: '0', start_ns: '0', end_ns: '0', speed: 1, error: '' } } as never);
    store.push(gps(2));
    store.setDevices([]);
    expect(store.buffer('/drone-1/gps')).toBeDefined();
  });
});
