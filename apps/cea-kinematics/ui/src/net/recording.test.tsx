import { act, fireEvent, render, screen, within } from '@testing-library/react';
import type { ReactNode } from 'react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { PlaybackBar, serverSlider } from '../components/PlaybackBar';
import { formatBytes, formatDuration, RecordingsMenu } from '../components/RecordingsMenu';
import { RecordControls, Toolbar } from '../components/Toolbar';
import { StudioConnection, type SocketLike } from './connection';
import { decodeFrame, encodeFrame, FrameType, makeFrame, type Frame } from '../protocol/frame';
import { encodeMessage } from '../protocol/message';
import { TelemetryStore } from '../store/telemetryStore';
import { parseServerState, parseSessions, type PlaybackState, type RecordingSession, type RecordingStatus, type ServerState } from '../store/types';
import { RecordingContext, StoreContext, type RecordingApi } from '../store/useStore';
import { DiagnosticsPanel, topicStats } from '../panels/DiagnosticsPanel';
import { FLEET, gps, imu, T0 } from '../test/fixtures';
import { Model } from 'flexlayout-react';
import { DEFAULT_LAYOUT } from '../layout/layout';

vi.mock('uplot', () => ({ default: class { setData() {} setSize() {} destroy() {} } }));
vi.mock('uplot/dist/uPlot.min.css', () => ({}));

// ---- helpers --------------------------------------------------------------------------------------------------------
const idle: RecordingStatus = { state: 'idle', session: '', label: '', started_unix_ms: 0, messages: 0, bytes: 0, dropped: 0, queue: 0, max_queue: 0, max_write_us: 0, last_error: '' };
const session = (over: Partial<RecordingSession> = {}): RecordingSession => ({
  id: 'rec-20261212-101500-000',
  label: 'field test',
  tenant: 'studio',
  created_unix_ms: 1_800_000_000_000,
  start_ns: T0.toString(),
  end_ns: (T0 + 63_500_000_000n).toString(),
  message_count: 1234,
  dropped: 0,
  file_bytes: 5_300_000,
  version: 1,
  state: 'finalized',
  gaps: 0,
  topics: [{ topic: '/drone-1/gps', schema: 'GpsFix', device_id: 'drone-1', frame_id: 'wgs84', count: 600 }],
  ...over,
});
const playbackState = (over: Partial<PlaybackState> = {}): PlaybackState => ({
  session: 'rec-20261212-101500-000',
  state: 'paused',
  position_ns: (T0 + 10_000_000_000n).toString(),
  start_ns: T0.toString(),
  end_ns: (T0 + 63_500_000_000n).toString(),
  speed: 1,
  epoch: 1,
  messages: 1234,
  next: 100,
  error: '',
  info: session(),
  ...over,
});
const live = (rec: Partial<RecordingStatus> = {}): ServerState => ({ mode: 'live', recording: { ...idle, ...rec } });
const replay = (over: Partial<PlaybackState> = {}): ServerState => ({ mode: 'playback', recording: idle, playback: playbackState(over) });
const json = (o: unknown) => JSON.stringify(o);

function api(): RecordingApi & { calls: [string, unknown?][] } {
  const calls: [string, unknown?][] = [];
  const ok = async () => ({ ok: true, text: '' });
  return {
    calls,
    start: async (l) => (calls.push(['start', l]), { ok: true, text: 'rec-x' }),
    stop: async () => (calls.push(['stop']), { ok: true, text: '' }),
    list: async () => (calls.push(['list']), { ok: true, sessions: [session(), session({ id: 'rec-b', label: '', state: 'recovered', dropped: 7, gaps: 2 })], text: '' }),
    open: async (id) => (calls.push(['open', id]), ok()),
    close: async () => (calls.push(['close']), ok()),
    playback: async (c, a) => (calls.push(['playback', [c, a]]), ok()),
  };
}

// ---- protocol + parsing -------------------------------------------------------------------------------------------------
describe('recording protocol', () => {
  it('the recording frame types round-trip and match the C++ numbering', () => {
    for (const [name, n] of [['recordStart', 16], ['recordStop', 17], ['listRecordings', 18], ['recordings', 19], ['openRecording', 20], ['closeRecording', 21], ['playback', 22], ['state', 23]] as const) {
      expect(FrameType[name]).toBe(n);
      const f = makeFrame(FrameType[name], { requestId: 5n, topic: 'rec-a', text: 'x', body: Uint8Array.from([1, 2]) });
      const back = decodeFrame(encodeFrame(f))!;
      expect(back.type).toBe(n);
      expect(back.topic).toBe('rec-a');
    }
    const bad = encodeFrame(makeFrame(FrameType.state));
    bad[3] = 30;
    expect(decodeFrame(bad)).toBeNull();
    bad[3] = 13;
    expect(decodeFrame(bad)).toBeNull();
  });

  it('parseServerState accepts well-formed states and rejects everything else', () => {
    expect(parseServerState(json(live()))?.mode).toBe('live');
    expect(parseServerState(json(replay()))?.playback?.epoch).toBe(1);
    for (const bad of ['', '{', 'null', '[]', json({ mode: 'x', recording: idle }), json({ mode: 'live' }), json({ mode: 'live', recording: { state: 'weird', messages: 0 } }),
      json({ mode: 'playback', recording: idle }), json({ mode: 'playback', recording: idle, playback: { session: 'a' } }),
      json({ mode: 'playback', recording: idle, playback: { ...playbackState(), state: 'warp' } }), json({ mode: 'playback', recording: idle, playback: { ...playbackState(), position_ns: 5 } })])
      expect(parseServerState(bad), bad).toBeNull();
  });

  it('parseSessions keeps only well-formed sessions', () => {
    expect(parseSessions(json({ sessions: [session(), { id: 5 }, null, 'x'] }))).toHaveLength(1);
    expect(parseSessions('{}')).toBeNull();
    expect(parseSessions('nope')).toBeNull();
  });
});

// ---- store: mode switching and isolation ---------------------------------------------------------------------------------
describe('store live/playback isolation', () => {
  const mk = () => new TelemetryStore(0, () => 0);

  it('live accepts untagged frames only; playback accepts only its recording and epoch', () => {
    const s = mk();
    expect(s.acceptsFrame('', 0n)).toBe(true);
    expect(s.acceptsFrame('rec-a', 1n)).toBe(false);
    s.applyServerState(replay({ epoch: 3 }));
    expect(s.acceptsFrame('', 0n)).toBe(false); // live frames are refused in playback
    expect(s.acceptsFrame('rec-20261212-101500-000', 3n)).toBe(true);
    expect(s.acceptsFrame('rec-20261212-101500-000', 2n)).toBe(false); // stale epoch
    expect(s.acceptsFrame('another-recording', 3n)).toBe(false);
    s.applyServerState(live());
    expect(s.acceptsFrame('rec-20261212-101500-000', 3n)).toBe(false);
    expect(s.acceptsFrame('', 0n)).toBe(true);
  });

  it('clears every buffer when the mode, recording or epoch changes, but not on a plain position update', () => {
    const s = mk();
    s.push(gps(1));
    s.push(imu(1));
    expect(s.topicNames()).toHaveLength(2);
    s.applyServerState(live({ state: 'recording', messages: 5 }));
    expect(s.topicNames()).toHaveLength(2); // a recording running in the background does not disturb live data
    s.applyServerState(replay({ epoch: 1 }));
    expect(s.topicNames()).toHaveLength(0); // entering playback: no live data left on screen
    expect(s.track('drone-1')).toHaveLength(0);
    s.push(gps(2));
    s.applyServerState(replay({ epoch: 1, position_ns: (T0 + 20_000_000_000n).toString() }));
    expect(s.topicNames()).toHaveLength(1); // the playhead moved, same epoch: keep
    s.applyServerState(replay({ epoch: 2 }));
    expect(s.topicNames()).toHaveLength(0); // seek: new epoch, clean slate
    s.push(gps(3));
    s.applyServerState(replay({ epoch: 2, session: 'rec-other' }));
    expect(s.topicNames()).toHaveLength(0); // different recording
    s.push(gps(4));
    s.applyServerState(live());
    expect(s.topicNames()).toHaveLength(0); // back to live: replayed data does not linger
    expect(s.mode).toBe('live');
  });

  it('clearServer forgets the mode (a new connection starts live)', () => {
    const s = mk();
    s.applyServerState(replay());
    expect(s.inPlayback).toBe(true);
    s.clearServer();
    expect(s.inPlayback).toBe(false);
    expect(s.server).toBeNull();
  });
});

// ---- connection --------------------------------------------------------------------------------------------------------------------
class FakeSocket implements SocketLike {
  binaryType = '';
  onopen: ((ev: unknown) => void) | null = null;
  onmessage: ((ev: { data: unknown }) => void) | null = null;
  onclose: ((ev: { code?: number; reason?: string }) => void) | null = null;
  onerror: ((ev: unknown) => void) | null = null;
  sent: Frame[] = [];
  send(d: Uint8Array) {
    const f = decodeFrame(d);
    if (f) this.sent.push(f);
  }
  close() {}
  receive(f: Frame) {
    const b = encodeFrame(f);
    this.onmessage?.({ data: b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength) });
  }
  last(type: number) {
    return [...this.sent].reverse().find((f) => f.type === type);
  }
}
const flush = async () => {
  for (let i = 0; i < 6; i++) await Promise.resolve();
};

describe('StudioConnection recording and playback', () => {
  let sock: FakeSocket;
  let store: TelemetryStore;
  let conn: StudioConnection;
  const dataFrame = (tag: string, epoch: bigint) => {
    const m = gps(1);
    return makeFrame(FrameType.data, { topic: m.topic, text: tag, requestId: epoch, body: encodeMessage(m) });
  };
  const answer = async (type: number, reply: Frame) => {
    await flush();
    const req = sock.last(type)!;
    sock.receive({ ...reply, requestId: req.requestId });
    await flush();
  };

  beforeEach(async () => {
    vi.useFakeTimers();
    store = new TelemetryStore(0, () => 0);
    sock = new FakeSocket();
    conn = new StudioConnection({ url: 'ws://127.0.0.1:1/', token: 't', store, socketFactory: () => sock, devicePollMs: 100000 });
    conn.start();
    sock.onopen?.({});
    await flush();
    sock.receive(makeFrame(FrameType.ack, { requestId: sock.last(FrameType.auth)!.requestId }));
    await flush();
  });
  afterEach(() => {
    conn.stop();
    vi.useRealTimers();
  });

  it('applies state frames and rejects malformed ones', () => {
    sock.receive(makeFrame(FrameType.state, { text: json(live({ state: 'recording', messages: 9 })) }));
    expect(store.server?.recording.messages).toBe(9);
    sock.receive(makeFrame(FrameType.state, { text: '{not json' }));
    expect(store.malformed).toBe(1);
    expect(store.server?.recording.messages).toBe(9); // the bad frame changed nothing
  });

  it('shows only frames that match the current mode and epoch, and counts the rest as stale', () => {
    sock.receive(dataFrame('', 0n)); // live frame in live mode: shown
    expect(store.topicNames()).toHaveLength(1);
    sock.receive(makeFrame(FrameType.state, { text: json(replay({ epoch: 4 })) }));
    expect(store.topicNames()).toHaveLength(0); // cleared on the mode switch
    sock.receive(dataFrame('', 0n)); // a straggling live frame
    sock.receive(dataFrame('rec-20261212-101500-000', 3n)); // previous epoch
    sock.receive(dataFrame('rec-other', 4n)); // other recording
    expect(store.topicNames()).toHaveLength(0);
    expect(store.staleDropped).toBe(3);
    sock.receive(dataFrame('rec-20261212-101500-000', 4n));
    expect(store.topicNames()).toHaveLength(1);
    expect(store.malformed).toBe(0);
  });

  it('a new connection starts live even if the old one was replaying', async () => {
    sock.receive(makeFrame(FrameType.state, { text: json(replay()) }));
    expect(store.inPlayback).toBe(true);
    const s2 = new FakeSocket();
    const c2 = new StudioConnection({ url: 'ws://127.0.0.1:1/', token: 't', store, socketFactory: () => s2, devicePollMs: 100000 });
    c2.start();
    s2.onopen?.({});
    await flush();
    s2.receive(makeFrame(FrameType.ack, { requestId: s2.last(FrameType.auth)!.requestId }));
    await flush();
    expect(store.inPlayback).toBe(false);
    c2.stop();
  });

  it('sends recording commands as frames and returns the server decision', async () => {
    const p = conn.recordStart('my run');
    await flush();
    const req = sock.last(FrameType.recordStart)!;
    expect(req.text).toBe('my run');
    sock.receive(makeFrame(FrameType.ack, { requestId: req.requestId, text: 'rec-1' }));
    expect(await p).toEqual({ ok: true, text: 'rec-1' });

    const q = conn.recordStop();
    await answer(FrameType.recordStop, makeFrame(FrameType.error, { text: 'denied by policy' }));
    expect(await q).toEqual({ ok: false, text: 'denied by policy' });

    const o = conn.openRecording('rec-1');
    await flush();
    expect(sock.last(FrameType.openRecording)!.topic).toBe('rec-1');
    sock.receive(makeFrame(FrameType.ack, { requestId: sock.last(FrameType.openRecording)!.requestId }));
    expect((await o).ok).toBe(true);

    const c = conn.playback('seek', { ns: '12345' });
    await flush();
    const pb = sock.last(FrameType.playback)!;
    expect(pb.text).toBe('seek');
    expect(new TextDecoder().decode(pb.body)).toBe('ns=12345');
    sock.receive(makeFrame(FrameType.ack, { requestId: pb.requestId }));
    expect((await c).ok).toBe(true);
    const cl = conn.closeRecording();
    await answer(FrameType.closeRecording, makeFrame(FrameType.ack));
    expect((await cl).ok).toBe(true);
  });

  it('lists recordings, and survives a malformed list', async () => {
    const p = conn.listRecordings();
    await answer(FrameType.listRecordings, makeFrame(FrameType.recordings, { text: json({ sessions: [session()], recording: idle }) }));
    const r = await p;
    expect(r.ok).toBe(true);
    expect(r.sessions[0]!.id).toBe('rec-20261212-101500-000');
    const q = conn.listRecordings();
    await answer(FrameType.listRecordings, makeFrame(FrameType.recordings, { text: 'garbage' }));
    expect((await q).ok).toBe(false);
    expect(store.malformed).toBe(1);
  });

  it('reports "not connected" instead of throwing after stop()', async () => {
    conn.stop();
    expect(await conn.recordStart('x')).toEqual({ ok: false, text: 'not connected' });
    expect((await conn.listRecordings()).ok).toBe(false);
    expect((await conn.playback('play')).ok).toBe(false);
  });
});

// ---- components ---------------------------------------------------------------------------------------------------------------------
function wrap(store: TelemetryStore, a: RecordingApi | null, ui: ReactNode) {
  return (
    <StoreContext.Provider value={store}>
      <RecordingContext.Provider value={a}>{ui}</RecordingContext.Provider>
    </StoreContext.Provider>
  );
}
const flushStore = (s: TelemetryStore) => act(() => s.flush());

describe('RecordControls', () => {
  const noop = () => {};
  it('idle: a Rec button that starts a recording', () => {
    const onStart = vi.fn();
    render(<RecordControls connected playback={false} rec={idle} onStart={onStart} onStop={noop} error="" />);
    fireEvent.click(screen.getByLabelText('Start recording'));
    expect(onStart).toHaveBeenCalled();
    expect(screen.queryByLabelText('Recording indicator')).toBeNull();
  });
  it('is disabled while disconnected or replaying (recording is of live data)', () => {
    const { rerender } = render(<RecordControls connected={false} playback={false} rec={idle} onStart={noop} onStop={noop} error="" />);
    expect((screen.getByLabelText('Start recording') as HTMLButtonElement).disabled).toBe(true);
    rerender(<RecordControls connected playback rec={idle} onStart={noop} onStop={noop} error="" />);
    expect((screen.getByLabelText('Start recording') as HTMLButtonElement).disabled).toBe(true);
  });
  it('recording: indicator with elapsed time and message count, and a Stop button', () => {
    vi.spyOn(Date, 'now').mockReturnValue(1_800_000_065_000);
    const onStop = vi.fn();
    render(<RecordControls connected playback={false} rec={{ ...idle, state: 'recording', started_unix_ms: 1_800_000_000_000, messages: 1234 }} onStart={noop} onStop={onStop} error="" />);
    expect(screen.getByLabelText('Recording indicator').textContent).toContain('REC 1:05 · 1,234 msgs');
    fireEvent.click(screen.getByLabelText('Stop recording'));
    expect(onStop).toHaveBeenCalled();
    vi.restoreAllMocks();
  });
  it('degraded and failed recordings are loud: drops and the error are shown', () => {
    const { rerender } = render(<RecordControls connected playback={false} rec={{ ...idle, state: 'degraded', dropped: 42, messages: 5 }} onStart={noop} onStop={noop} error="" />);
    expect(screen.getByLabelText('Recording indicator').textContent).toContain('42 dropped');
    rerender(<RecordControls connected playback={false} rec={{ ...idle, state: 'failed', last_error: 'storage I/O error' }} onStart={noop} onStop={noop} error="" />);
    expect(screen.getByLabelText('Recording indicator').textContent).toContain('REC FAILED: storage I/O error');
  });
  it('shows an action error', () => {
    render(<RecordControls connected playback={false} rec={idle} onStart={noop} onStop={noop} error="Recording was refused" />);
    expect(screen.getByRole('alert').textContent).toContain('refused');
  });
});

describe('Toolbar recording integration', () => {
  it('Rec in the toolbar calls the recording API and the indicator follows the server state', async () => {
    const store = new TelemetryStore(0, () => 0);
    store.setStatus({ phase: 'connected', detail: 'ok' });
    const a = api();
    const model = Model.fromJson(DEFAULT_LAYOUT);
    render(wrap(store, a, <Toolbar model={model} version={0} onResetLayout={() => {}} onConnect={() => {}} onDisconnect={() => {}} />));
    await act(async () => fireEvent.click(screen.getByLabelText('Start recording')));
    expect(a.calls[0]).toEqual(['start', '']);
    act(() => store.applyServerState(live({ state: 'recording', started_unix_ms: Date.now(), messages: 3 })));
    flushStore(store);
    expect(screen.getByLabelText('Recording indicator').textContent).toContain('3 msgs');
    await act(async () => fireEvent.click(screen.getByLabelText('Stop recording')));
    expect(a.calls[1]).toEqual(['stop']);
  });
});

describe('RecordingsMenu', () => {
  it('lists stored sessions with their metadata, flags recovered ones, and opens one', async () => {
    const store = new TelemetryStore(0, () => 0);
    const a = api();
    const onClose = vi.fn();
    await act(async () => void render(wrap(store, a, <RecordingsMenu onClose={onClose} />)));
    expect(screen.getByText('rec-20261212-101500-000')).toBeTruthy();
    expect(screen.getByText('field test')).toBeTruthy();
    expect(screen.getAllByText(/1:03\.5/).length).toBe(2); // duration of both sessions
    expect(screen.getAllByText(/1,234 msgs/).length).toBe(2);
    expect(screen.getAllByText(/5\.1 MB/).length).toBe(2);
    expect(screen.getByText('recovered')).toBeTruthy();
    expect(screen.getByText(/7 dropped \(2 gaps\)/)).toBeTruthy();
    await act(async () => fireEvent.click(screen.getByLabelText('Open rec-20261212-101500-000')));
    expect(a.calls.at(-1)).toEqual(['open', 'rec-20261212-101500-000']);
    expect(onClose).toHaveBeenCalled();
  });
  it('shows why an open failed and keeps the list', async () => {
    const store = new TelemetryStore(0, () => 0);
    const a = { ...api(), open: async () => ({ ok: false, text: 'recording data is corrupt' }) };
    await act(async () => void render(wrap(store, a, <RecordingsMenu onClose={() => {}} />)));
    await act(async () => fireEvent.click(screen.getAllByText('Open')[0]!));
    expect(screen.getByText(/recording data is corrupt/)).toBeTruthy();
  });
  it('explains an empty list and formats sizes/durations', async () => {
    const store = new TelemetryStore(0, () => 0);
    const a = { ...api(), list: async () => ({ ok: true, sessions: [], text: '' }) };
    await act(async () => void render(wrap(store, a, <RecordingsMenu onClose={() => {}} />)));
    expect(screen.getByText(/No recordings yet/)).toBeTruthy();
    expect(formatBytes(512)).toBe('512 B');
    expect(formatBytes(2048)).toBe('2.0 kB');
    expect(formatDuration(75_300_000_000n)).toBe('1:15.3');
    expect(formatDuration(-1n)).toBe('0:00.0');
  });
});

describe('PlaybackBar with a recording open', () => {
  const setup = (over: Partial<PlaybackState> = {}) => {
    const store = new TelemetryStore(0, () => 0);
    act(() => store.applyServerState(replay(over)));
    flushStore(store);
    const a = api();
    render(wrap(store, a, <PlaybackBar />));
    return { store, a };
  };
  const last = (a: ReturnType<typeof api>) => a.calls.at(-1);

  it('is clearly a recording: PLAYBACK chip, recorded time, state and progress', () => {
    setup();
    expect(screen.getByText('PLAYBACK')).toBeTruthy();
    expect(screen.getByLabelText('Playback state').textContent).toBe('PAUSED');
    expect(screen.getByLabelText('Progress').textContent).toBe('0:10.0 / 1:03.5');
    expect(screen.getByLabelText('Recorded time').textContent).toMatch(/\d+:\d\d:\d\d\.\d{3} (AM|PM)/);
    expect(screen.queryByLabelText('Time basis')).toBeNull(); // the live-buffer controls are not offered
  });
  it('every control is a server command', () => {
    const { a } = setup();
    fireEvent.click(screen.getByLabelText('Play'));
    expect(last(a)).toEqual(['playback', ['play', undefined]]);
    fireEvent.click(screen.getByLabelText('Step forward'));
    expect(last(a)).toEqual(['playback', ['step', { dir: '1' }]]);
    fireEvent.click(screen.getByLabelText('Step back'));
    expect(last(a)).toEqual(['playback', ['step', { dir: '-1' }]]);
    fireEvent.click(screen.getByLabelText('Jump to beginning'));
    expect(last(a)).toEqual(['playback', ['begin', undefined]]);
    fireEvent.click(screen.getByLabelText('Jump to end'));
    expect(last(a)).toEqual(['playback', ['end', undefined]]);
    fireEvent.click(screen.getByLabelText('Stop'));
    expect(last(a)).toEqual(['playback', ['stop', undefined]]);
    fireEvent.change(screen.getByLabelText('Playback speed'), { target: { value: '4' } });
    expect(last(a)).toEqual(['playback', ['speed', { x: '4' }]]);
    fireEvent.click(screen.getByLabelText('Back to live'));
    expect(last(a)).toEqual(['close']);
  });
  it('shows Pause while playing and sends pause', () => {
    const { a } = setup({ state: 'playing', speed: 2 });
    expect((screen.getByLabelText('Playback speed') as HTMLSelectElement).value).toBe('2');
    fireEvent.click(screen.getByLabelText('Pause'));
    expect(last(a)).toEqual(['playback', ['pause', undefined]]);
  });
  it('seeks by recorded timestamp from the slider (start + fraction of the duration)', () => {
    const { a } = setup();
    fireEvent.change(screen.getByLabelText('Seek'), { target: { value: '500' } });
    const [, [cmd, args]] = last(a) as ['playback', [string, { ns: string }]];
    expect(cmd).toBe('seek');
    expect(BigInt(args.ns)).toBe(T0 + 31_750_000_000n);
    expect(serverSlider(T0 + 31_750_000_000n, T0, T0 + 63_500_000_000n)).toBe(500);
    expect(serverSlider(5n, 5n, 5n)).toBe(0);
  });
  it('surfaces a playback error (corrupt recording)', () => {
    setup({ error: 'recording data is corrupt' });
    expect(screen.getByRole('alert').textContent).toContain('corrupt');
  });
});

describe('panels during playback', () => {
  it('Diagnostics does not call replayed data stale and labels it as a replay', () => {
    let t = 0;
    const store = new TelemetryStore(0, () => t);
    store.setDevices(FLEET);
    for (let i = 0; i < 10; i++) store.push({ ...gps(i), receiveNs: T0 + BigInt(i) * 100_000_000n });
    t += 60_000; // a minute of wall time passes while the playback is paused
    expect(topicStats(store, '/drone-1/gps', 10, true, false).stale).toBe(true);
    expect(topicStats(store, '/drone-1/gps', 10, true, true).stale).toBe(false);
    act(() => store.applyServerState(replay()));
    store.push(gps(1));
    store.setDevices(FLEET);
    flushStore(store);
    render(wrap(store, null, <DiagnosticsPanel />));
    expect(screen.getByText('n/a (playback)')).toBeTruthy();
    expect(within(screen.getByLabelText('Topic diagnostics')).getByText(/replay/)).toBeTruthy();
  });
});
