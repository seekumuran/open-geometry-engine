import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { ConnectDialog, DEFAULT_URL, validateUrl, type ConnectSettings } from './components/ConnectDialog';
import { PlaybackBar } from './components/PlaybackBar';
import { Toolbar } from './components/Toolbar';
import { LAYOUT_STORAGE_KEY, loadModel } from './layout/layout';
import { Workspace } from './layout/Workspace';
import { StudioConnection } from './net/connection';
import { TelemetryStore } from './store/telemetryStore';
import { CommandContext, RecordingContext, StoreContext, type CommandApi, type RecordingApi } from './store/useStore';

/** `#token=…&url=…` hand-off from the server's printed link; the fragment is stripped immediately. */
/** `url` if it is an acceptable (loopback ws://) server address, else undefined. */
export function safeUrl(url: string | undefined): string | undefined {
  return url && validateUrl(url) === null ? url : undefined;
}

export function readHandoff(hash: string): Partial<ConnectSettings> {
  const p = new URLSearchParams(hash.replace(/^#/, ''));
  const out: Partial<ConnectSettings> = {};
  const token = p.get('token');
  const url = p.get('url');
  if (token) out.token = token;
  if (url) out.url = url;
  return out;
}

function sessionGet(k: string): string {
  try {
    return sessionStorage.getItem(k) ?? '';
  } catch {
    return '';
  }
}

export function App() {
  const store = useMemo(() => new TelemetryStore(), []);
  const [model, setModel] = useState(() => loadModel());
  const [dialog, setDialog] = useState(false);
  const [error, setError] = useState('');
  const conn = useRef<StudioConnection | null>(null);
  const [layoutVersion, setLayoutVersion] = useState(0);
  const [settings, setSettings] = useState<ConnectSettings>(() => {
    const h = readHandoff(window.location.hash);
    if (h.token || h.url) window.history.replaceState(null, '', window.location.pathname + window.location.search);
    let stored = '';
    try {
      stored = localStorage.getItem('cea-studio.url') ?? '';
    } catch {
      /* storage unavailable */
    }
    // Never send a token to a host that is not loopback, whatever a link or storage says.
    return { url: safeUrl(h.url) ?? safeUrl(stored) ?? DEFAULT_URL, token: h.token ?? sessionGet('cea-studio.token') };
  });

  const connect = useCallback(
    (s: ConnectSettings) => {
      conn.current?.stop();
      setSettings(s);
      try {
        localStorage.setItem('cea-studio.url', s.url);
        sessionStorage.setItem('cea-studio.token', s.token);
      } catch {
        /* storage unavailable: connection still works */
      }
      const c = new StudioConnection({ url: s.url, token: s.token, store });
      conn.current = c;
      c.start();
      setDialog(false);
    },
    [store],
  );

  // Auto-connect when a token is already known (hand-off link or this tab's session); else prompt.
  useEffect(() => {
    if (settings.token) connect(settings);
    else setDialog(true);
    return () => conn.current?.stop();
    // run once on mount
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  // A rejected credential reopens the dialog with the reason.
  useEffect(() => {
    const check = () => {
      if (store.status.phase === 'rejected') {
        setError(store.status.detail);
        setDialog(true);
      }
    };
    return store.subscribe(check);
  }, [store]);

  useEffect(() => () => store.dispose(), [store]);

  const commands = useMemo<CommandApi>(
    () => ({
      send: (id, name, args) => conn.current?.command(id, name, args) ?? Promise.resolve({ ok: false, message: 'not connected' }),
      createDevice: (id, type, config) => conn.current?.createDevice(id, type, config) ?? Promise.resolve({ ok: false, message: 'not connected' }),
      removeDevice: (id) => conn.current?.removeDevice(id) ?? Promise.resolve({ ok: false, message: 'not connected' }),
      listGeometry: async () => (await conn.current?.listGeometry()) ?? null,
      analyze: async (kind, id) => (await conn.current?.analyze(kind, id)) ?? { ok: false, report: null, text: 'not connected' },
    }),
    [],
  );

  const recording = useMemo<RecordingApi>(() => {
    const none = { ok: false, text: 'not connected' };
    return {
      start: async (label) => (await conn.current?.recordStart(label)) ?? none,
      stop: async () => (await conn.current?.recordStop()) ?? none,
      list: async () => (await conn.current?.listRecordings()) ?? { ok: false, sessions: [], text: 'not connected' },
      open: async (id) => (await conn.current?.openRecording(id)) ?? none,
      close: async () => (await conn.current?.closeRecording()) ?? none,
      playback: async (cmd, args) => (await conn.current?.playback(cmd, args)) ?? none,
    };
  }, []);

  const reset = () => {
    try {
      localStorage.removeItem(LAYOUT_STORAGE_KEY);
    } catch {
      /* ignore */
    }
    setModel(loadModel(null));
    setLayoutVersion((v) => v + 1);
  };

  return (
    <StoreContext.Provider value={store}>
      <CommandContext.Provider value={commands}>
        <RecordingContext.Provider value={recording}>
        <div className="app">
          <Toolbar
            model={model}
            version={layoutVersion}
            onResetLayout={reset}
            onConnect={() => { setError(''); setDialog(true); }}
            onDisconnect={() => conn.current?.stop()}
          />
          <Workspace key={layoutVersion} model={model} />
          <PlaybackBar />
          {dialog && (
            <ConnectDialog
              initial={settings}
              error={error}
              onConnect={connect}
              onCancel={() => setDialog(false)}
            />
          )}
        </div>
        </RecordingContext.Provider>
      </CommandContext.Provider>
    </StoreContext.Provider>
  );
}
