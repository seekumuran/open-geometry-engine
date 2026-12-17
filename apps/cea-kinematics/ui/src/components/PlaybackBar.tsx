import { useEffect, useRef, useState } from 'react';
import { formatTod } from './common';
import { formatDuration } from './RecordingsMenu';
import { useRecording, useStore, useTelemetryStore } from '../store/useStore';

const SPEEDS = [0.25, 0.5, 1, 2, 4];

/** Drives store.tick() with real elapsed time while the store is in `playing` mode. */
export function usePlaybackClock(): void {
  const store = useTelemetryStore();
  const mode = useStore((s) => s.mode);
  useEffect(() => {
    if (mode !== 'playing') return;
    let raf = 0;
    let last = performance.now();
    const loop = (now: number) => {
      store.tick(now - last);
      last = now;
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => cancelAnimationFrame(raf);
  }, [store, mode]);
}

export function sliderValue(cursor: bigint | null, tail: bigint | null, head: bigint | null): number {
  if (cursor === null || tail === null || head === null || head <= tail) return 1000;
  return Number(((cursor - tail) * 1000n) / (head - tail));
}

/** "SEC" display: seconds since the oldest buffered message. */
export function formatSeconds(cursor: bigint | null, tail: bigint | null): string {
  if (cursor === null || tail === null) return '—';
  return `${(Number((cursor - tail) / 1000n) / 1e6).toFixed(3)} s`;
}

const SERVER_SPEEDS = [0.1, 0.25, 0.5, 1, 2, 4, 8, 16];

/** Position of a server playhead as a 0..1000 slider value. */
export function serverSlider(position: bigint, start: bigint, end: bigint): number {
  return end <= start ? 0 : Number(((position - start) * 1000n) / (end - start));
}

/** Playback controls while this client replays a stored recording: every control is a server command. */
export function RecordingPlaybackBar() {
  const api = useRecording();
  const pb = useStore((s) => s.server?.playback);
  const lastSeek = useRef(0);
  const [dragging, setDragging] = useState<number | null>(null);
  if (!pb || !api) return null;
  const start = BigInt(pb.start_ns);
  const end = BigInt(pb.end_ns);
  const pos = BigInt(pb.position_ns);
  const playing = pb.state === 'playing';
  const seekTo = (permille: number, final: boolean) => {
    const now = performance.now();
    if (!final && now - lastSeek.current < 80) return;  // throttle while dragging
    lastSeek.current = now;
    void api.playback('seek', { ns: (start + ((end - start) * BigInt(Math.round(permille))) / 1000n).toString() });
  };
  const value = dragging ?? serverSlider(pos, start, end);
  return (
    <div className="playback recording-playback" role="group" aria-label="Recording playback">
      <span className="mode-chip playback" title={`Replaying ${pb.session}: recorded data, not live`}>PLAYBACK</span>
      <select value={pb.speed} onChange={(e) => void api.playback('speed', { x: e.target.value })} aria-label="Playback speed">
        {SERVER_SPEEDS.map((s) => (
          <option key={s} value={s}>
            {s}x
          </option>
        ))}
      </select>
      <div className="nav">
        <button onClick={() => void api.playback('begin')} aria-label="Jump to beginning" title="Jump to the beginning">⏮</button>
        <button onClick={() => void api.playback('step', { dir: '-1' })} aria-label="Step back" title="Previous message time">⏪</button>
      </div>
      <button className="play" onClick={() => void api.playback(playing ? 'pause' : 'play')} aria-label={playing ? 'Pause' : 'Play'} title={playing ? 'Pause' : 'Play'}>
        {playing ? '❚❚' : '▶'}
      </button>
      <div className="nav">
        <button onClick={() => void api.playback('step', { dir: '1' })} aria-label="Step forward" title="Next message time">⏩</button>
        <button onClick={() => void api.playback('end')} aria-label="Jump to end" title="Jump to the end">⏭</button>
        <button onClick={() => void api.playback('stop')} aria-label="Stop" title="Stop and return to the beginning">■</button>
      </div>
      <div className="seek">
        <input
          type="range"
          min={0}
          max={1000}
          value={value}
          aria-label="Seek"
          onChange={(e) => {
            setDragging(Number(e.target.value));
            seekTo(Number(e.target.value), false);
          }}
          onPointerUp={() => {
            if (dragging !== null) seekTo(dragging, true);
            setDragging(null);
          }}
          onKeyUp={(e) => {
            if (e.key.startsWith('Arrow') || e.key === 'Home' || e.key === 'End') {
              seekTo(Number((e.target as HTMLInputElement).value), true);
              setDragging(null);
            }
          }}
          title={`${pb.messages.toLocaleString()} recorded messages`}
        />
      </div>
      <span className={`pstate ${pb.state}`} aria-label="Playback state">{pb.state.toUpperCase()}</span>
      <span className="time" aria-label="Recorded time">{formatTod(pos)}</span>
      <span className="dim progress" aria-label="Progress">{formatDuration(pos - start)} / {formatDuration(end - start)}</span>
      {pb.error && <span className="rec-err" role="alert">{pb.error}</span>}
      <button className="live" onClick={() => void api.close()} aria-label="Back to live" title="Leave the recording and return to live telemetry">LIVE</button>
    </div>
  );
}

/** Full-width bar on the bottom edge. Live: time basis, speed, loop, play/pause, seek over the client buffer. Recording: server-driven playback. */
export function PlaybackBar() {
  const inPlayback = useStore((s) => s.inPlayback);
  return inPlayback ? <RecordingPlaybackBar /> : <LivePlaybackBar />;
}

/** Live mode: operates on the roughly 12 s client-side buffer (not a recording). */
export function LivePlaybackBar() {
  const store = useTelemetryStore();
  usePlaybackClock();
  const [tod, setTod] = useState<'TOD' | 'SEC'>('TOD');
  const v = useStore((s) => ({ mode: s.mode, speed: s.speed, basis: s.basis, loop: s.loop, cursor: s.cursorNs(), head: s.headNs(), tail: s.tailNs() }));
  const have = v.head !== null && v.tail !== null;
  const seekTo = (permille: number) => {
    if (v.tail === null || v.head === null) return;
    store.seek(v.tail + ((v.head - v.tail) * BigInt(Math.round(permille))) / 1000n);
  };
  const playing = v.mode === 'playing';
  const spanS = have ? Number((v.head! - v.tail!) / 1_000_000_000n) : 0;
  return (
    <div className="playback" role="group" aria-label="Playback">
      <select value={v.basis} onChange={(e) => store.setBasis(e.target.value as 'receive' | 'device')} aria-label="Time basis" title="Which timestamp places messages on the timeline">
        <option value="receive">Receive time</option>
        <option value="device">Device time</option>
      </select>
      <select value={v.speed} onChange={(e) => store.setSpeed(Number(e.target.value))} aria-label="Playback speed">
        {SPEEDS.map((s) => (
          <option key={s} value={s}>
            {s}x
          </option>
        ))}
      </select>
      <button className="icon" aria-pressed={v.loop} onClick={() => store.setLoop(!v.loop)} aria-label="Loop" title="Loop the buffered range while playing">
        ⟲
      </button>
      <button
        className="play"
        onClick={() => (playing || v.mode === 'live' ? store.pause() : store.play())}
        disabled={!have}
        aria-label={playing || v.mode === 'live' ? 'Pause' : 'Play'}
        title={v.mode === 'live' ? 'Pause (freeze at the current time)' : playing ? 'Pause' : 'Play from the cursor'}
      >
        {playing || v.mode === 'live' ? '❚❚' : '▶'}
      </button>
      <div className="seek">
        <input
          type="range"
          min={0}
          max={1000}
          value={sliderValue(v.cursor, v.tail, v.head)}
          onChange={(e) => seekTo(Number(e.target.value))}
          disabled={!have}
          aria-label="Seek"
          title={`Live buffer, ${spanS} s. Playback runs over data held in this tab; it is not a recording.`}
        />
      </div>
      <button className={v.mode === 'live' ? 'live active' : 'live'} onClick={() => store.goLive()} aria-pressed={v.mode === 'live'} title="Follow the newest data">
        LIVE
      </button>
      <span className="time" aria-label="Cursor time">
        {tod === 'TOD' ? formatTod(v.cursor) : formatSeconds(v.cursor, v.tail)}
      </span>
      <select value={tod} onChange={(e) => setTod(e.target.value as 'TOD' | 'SEC')} aria-label="Time format" title="Time of day / seconds since buffer start">
        <option value="TOD">TOD</option>
        <option value="SEC">SEC</option>
      </select>
      <div className="nav">
        <button onClick={() => store.stepMessage(-1)} disabled={!have} aria-label="Previous message" title="Previous message">
          ⏮
        </button>
        <button onClick={() => store.stepMessage(1)} disabled={!have} aria-label="Next message" title="Next message">
          ⏭
        </button>
      </div>
    </div>
  );
}
