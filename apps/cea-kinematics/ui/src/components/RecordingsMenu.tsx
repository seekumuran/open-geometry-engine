import { useCallback, useEffect, useState } from 'react';
import { formatTod } from './common';
import { useRecording, useStore } from '../store/useStore';
import type { RecordingSession } from '../store/types';

export function formatBytes(n: number): string {
  if (n < 1024) return `${n} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} kB`;
  return `${(n / 1024 / 1024).toFixed(1)} MB`;
}

export function formatDuration(ns: bigint): string {
  const total = Number(ns / 1_000_000n) / 1000;
  if (!(total >= 0)) return '0:00.0';
  const m = Math.floor(total / 60);
  const s = total - m * 60;
  return `${m}:${s.toFixed(1).padStart(4, '0')}`;
}

export const sessionDuration = (s: Pick<RecordingSession, 'start_ns' | 'end_ns'>): bigint => BigInt(s.end_ns) - BigInt(s.start_ns);

/** Stored recording sessions of this tenant, with their metadata; opening one switches this client to playback. */
export function RecordingsMenu({ onClose }: { onClose: () => void }) {
  const api = useRecording();
  const playback = useStore((s) => s.server?.playback);
  const [sessions, setSessions] = useState<RecordingSession[]>([]);
  const [note, setNote] = useState('Loading…');
  const refresh = useCallback(async () => {
    if (!api) return;
    const r = await api.list();
    setSessions(r.sessions);
    setNote(r.ok ? (r.sessions.length === 0 ? 'No recordings yet. Press Rec to capture the live telemetry.' : '') : `Cannot list recordings: ${r.text}`);
  }, [api]);
  useEffect(() => {
    void refresh();
  }, [refresh]);

  const open = async (id: string) => {
    const r = await api?.open(id);
    if (r && !r.ok) setNote(`Cannot open ${id}: ${r.text}`);
    else onClose();
  };
  return (
    <div className="recordings-pop" role="dialog" aria-label="Recordings">
      <div className="recordings-head">
        <strong>Recordings</strong>
        <span className="dim">stored on the server</span>
        <button className="icon" onClick={() => void refresh()} aria-label="Refresh recordings" title="Refresh">
          ↻
        </button>
        <button className="icon" onClick={onClose} aria-label="Close recordings">
          ×
        </button>
      </div>
      {note && <div className="dim recordings-note">{note}</div>}
      <ul className="recordings-list">
        {sessions.map((s) => (
          <li key={s.id} className={playback?.session === s.id ? 'sel' : ''}>
            <div className="row1">
              <span className="mono">{s.id}</span>
              {s.label && <span className="dim">{s.label}</span>}
              {s.state === 'recovered' && <span className="warn" title="No valid footer: rebuilt by scanning, e.g. after an interrupted recording">recovered</span>}
              <button onClick={() => void open(s.id)} aria-label={`Open ${s.id}`}>
                Open
              </button>
            </div>
            <div className="row2 dim">
              {formatTod(BigInt(s.start_ns))} · {formatDuration(sessionDuration(s))} · {s.message_count.toLocaleString()} msgs · {s.topics.length} topics · {formatBytes(s.file_bytes)}
              {s.dropped > 0 && <span className="warn"> · {s.dropped} dropped{s.gaps ? ` (${s.gaps} gaps)` : ''}</span>}
              <span> · format v{s.version}</span>
            </div>
          </li>
        ))}
      </ul>
    </div>
  );
}
