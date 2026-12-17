import { useState } from 'react';
import type { Model } from 'flexlayout-react';
import { isVisible, togglePanel } from '../layout/layout';
import { PANEL_IDS, PANELS } from '../layout/panels';
import type { TelemetryStore } from '../store/telemetryStore';
import { sourceOf, type DataSource } from '../store/types';
import { useRecording, useStore, useTick } from '../store/useStore';
import { RecordingsMenu } from './RecordingsMenu';

interface Props {
  model: Model;
  onResetLayout: () => void;
  onConnect: () => void;
  onDisconnect: () => void;
  version: number; // bumps when the layout model is replaced, to refresh the menu
}

/** The data sources currently streaming, from message metadata (never assumed). */
function activeSources(s: TelemetryStore): DataSource[] {
  const set = new Set<DataSource>();
  for (const t of s.topicNames()) set.add(sourceOf(s.at(t, null)));
  return [...set];
}

/** Compact application bar: session identity, data-source tags, connection state, utility icons. */
export function Toolbar({ model, onResetLayout, onConnect, onDisconnect }: Props) {
  const [menu, setMenu] = useState(false);
  const [recordings, setRecordings] = useState(false);
  const [recError, setRecError] = useState('');
  const rec = useRecording();
  const tick = useTick(1000);
  const { status, sources, server } = useStore((s) => ({ status: s.status, sources: activeSources(s), server: s.server }), [tick]);
  const connected = status.phase === 'connected';
  return (
    <header className="toolbar">
      <span className="brand" aria-hidden>
        ◆
      </span>
      <div className="session" title="Live telemetry buffer from cea-studio-server; nothing is recorded to disk">
        <span aria-hidden>▤</span>
        <span>{connected ? 'cea-studio-server' : 'no session'}</span>
        {sources.length === 0 ? <span className="dim">no data</span> : sources.map((s) => <span key={s} className="tag">{s.toUpperCase()}</span>)}
      </div>
      <div className="spacer" />
      <RecordControls
        connected={connected}
        playback={server?.mode === 'playback'}
        rec={server?.recording}
        onStart={async () => {
          const r = await rec?.start('');
          setRecError(r && !r.ok ? `Cannot record: ${r.text}` : '');
        }}
        onStop={async () => {
          const r = await rec?.stop();
          setRecError(r && !r.ok ? `Cannot stop: ${r.text}` : '');
        }}
        error={recError}
      />
      <div className="menu-wrap">
        <button className="rec-menu-btn" onClick={() => setRecordings(!recordings)} aria-expanded={recordings} disabled={!connected} title="Stored recordings">
          Recordings ▾
        </button>
        {recordings && <RecordingsMenu onClose={() => setRecordings(false)} />}
      </div>
      <span className="status" role="status" title={status.detail}>
        <span className={`dot ${status.phase}`} />
        {status.phase}
      </span>
      <div className="menu-wrap">
        <button className="icon" onClick={() => setMenu(!menu)} aria-expanded={menu} aria-haspopup="menu" aria-label="Panels" title="Show or hide panels">
          ▦
        </button>
        {menu && (
          <div className="menu" role="menu">
            {PANEL_IDS.map((id) => (
              <label key={id} role="menuitemcheckbox" aria-checked={isVisible(model, id)}>
                <input type="checkbox" checked={isVisible(model, id)} onChange={() => { togglePanel(model, id); setMenu(false); }} />
                {PANELS[id].title}
              </label>
            ))}
            <hr />
            <button onClick={() => { onResetLayout(); setMenu(false); }}>Reset layout</button>
          </div>
        )}
      </div>
      <button className="icon" onClick={connected ? onDisconnect : onConnect} aria-label={connected ? 'Disconnect' : 'Connect'} title={connected ? 'Disconnect' : 'Connect to a Studio server'}>
        {connected ? '⏻' : '⏼'}
      </button>
    </header>
  );
}

/** Record / stop button and the recording indicator (elapsed time, messages written, drops, failure). */
export function RecordControls({ connected, playback, rec, onStart, onStop, error }: {
  connected: boolean;
  playback: boolean;
  rec: import('../store/types').RecordingStatus | undefined;
  onStart: () => void;
  onStop: () => void;
  error: string;
}) {
  const active = rec?.state === 'recording' || rec?.state === 'degraded';
  const failed = rec?.state === 'failed';
  const elapsedS = rec && active ? Math.max(0, Math.floor((Date.now() - rec.started_unix_ms) / 1000)) : 0;
  return (
    <div className="rec-controls" role="group" aria-label="Recording">
      {active || failed ? (
        <>
          <span className={`rec-ind ${failed ? 'failed' : rec?.state === 'degraded' ? 'degraded' : ''}`} role="status" aria-label="Recording indicator">
            <span className="rec-dot" />
            {failed
              ? `REC FAILED: ${rec?.last_error ?? ''}`
              : `REC ${Math.floor(elapsedS / 60)}:${String(elapsedS % 60).padStart(2, '0')} · ${rec?.messages.toLocaleString()} msgs`}
            {rec && rec.dropped > 0 && <span className="rec-drop"> · ⚠ {rec.dropped.toLocaleString()} dropped</span>}
          </span>
          <button onClick={onStop} aria-label="Stop recording" title="Stop and finalize the recording">
            ■ Stop
          </button>
        </>
      ) : (
        <button onClick={onStart} disabled={!connected || playback} aria-label="Start recording" title={playback ? 'Return to live to record' : 'Record the live telemetry on the server'}>
          <span className="rec-dot idle" /> Rec
        </button>
      )}
      {error && <span className="rec-err" role="alert">{error}</span>}
    </div>
  );
}
