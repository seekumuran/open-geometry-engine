import { useEffect, useRef, useState } from 'react';
import { Empty, usePanelConfig } from '../components/common';
import { useStore, useTelemetryStore, useTick } from '../store/useStore';
import { sourceOf } from '../store/types';
import type { FieldValue, Message } from '../protocol/message';
import type { PanelProps } from './types';

export function hexPreview(b: Uint8Array | null, max = 48): string {
  if (!b) return '';
  const head = Array.from(b.subarray(0, max), (x) => x.toString(16).padStart(2, '0')).join(' ');
  return b.length > max ? `${head} … (+${b.length - max} bytes)` : head;
}

export function formatField(v: FieldValue): string {
  if (v === null) return 'null';
  if (typeof v === 'string') return JSON.stringify(v);
  if (typeof v === 'bigint') return `${v}n`;
  return Number.isInteger(v) ? String(v) : v.toPrecision(15).replace(/\.?0+$/, '');
}

/** Message as readable structured JSON (bigints become strings, blobs are summarised). */
export function messageToJson(m: Message): string {
  return JSON.stringify(
    {
      device_id: m.deviceId,
      topic: m.topic,
      schema: m.schema,
      frame_id: m.frameId,
      timestamp_ns: m.timestampNs.toString(),
      receive_ns: m.receiveNs.toString(),
      sequence: m.sequence.toString(),
      fields: Object.fromEntries(Object.entries(m.fields).map(([k, v]) => [k, typeof v === 'bigint' ? v.toString() : v])),
      metadata: m.metadata,
      blob: m.blob ? { bytes: m.blob.length, preview_hex: hexPreview(m.blob, 24) } : null,
    },
    null,
    2,
  );
}

export type TreeNode =
  | { path: string; key: string; kind: 'obj' | 'arr'; hint: string; children: TreeNode[] }
  | { path: string; key: string; kind: 'num' | 'str'; text: string };

const num = (path: string, key: string, text: string): TreeNode => ({ path, key, kind: 'num', text });
const str = (path: string, key: string, text: string): TreeNode => ({ path, key, kind: 'str', text });

const isoOf = (ns: bigint): string => {
  const d = new Date(Number(ns / 1_000_000n));
  return Number.isNaN(d.getTime()) ? '' : d.toISOString();
};

const nsStamp = (ns: bigint): string => {
  const s = ns / 1_000_000_000n;
  return `${s}.${(ns % 1_000_000_000n).toString().padStart(9, '0')}`;
};

/** Hierarchical view of a message: header {} first, then the payload fields, metadata and blob. */
export function messageTree(m: Message): TreeNode[] {
  const header: TreeNode[] = [
    num('header.seq', 'seq', m.sequence.toString()),
    {
      path: 'header.stamp',
      key: 'stamp',
      kind: 'obj',
      hint: '{} 3 keys',
      children: [
        num('header.stamp.device', 'device', nsStamp(m.timestampNs)),
        num('header.stamp.receive', 'receive', nsStamp(m.receiveNs)),
        str('header.stamp.iso', 'device_utc', JSON.stringify(isoOf(m.timestampNs))),
      ],
    },
    str('header.frame_id', 'frame_id', JSON.stringify(m.frameId)),
    str('header.device_id', 'device_id', JSON.stringify(m.deviceId)),
    str('header.schema', 'schema', JSON.stringify(m.schema)),
  ];
  const nodes: TreeNode[] = [{ path: 'header', key: 'header', kind: 'obj', hint: `{} ${header.length} keys`, children: header }];
  for (const [k, v] of Object.entries(m.fields)) {
    nodes.push(typeof v === 'string' ? str(`f.${k}`, k, JSON.stringify(v)) : num(`f.${k}`, k, formatField(v)));
  }
  const meta = Object.entries(m.metadata);
  if (meta.length)
    nodes.push({ path: 'metadata', key: 'metadata', kind: 'obj', hint: `{} ${meta.length} keys`, children: meta.map(([k, v]) => str(`metadata.${k}`, k, JSON.stringify(v))) });
  if (m.blob)
    nodes.push({
      path: 'blob',
      key: 'blob',
      kind: 'arr',
      hint: `[] ${m.blob.length} bytes`,
      children: [str('blob.preview', 'preview', hexPreview(m.blob, 24))],
    });
  return nodes;
}

function Tree({ nodes, open, toggle }: { nodes: TreeNode[]; open: ReadonlySet<string>; toggle: (p: string) => void }) {
  return (
    <>
      {nodes.map((n) => {
        const branch = n.kind === 'obj' || n.kind === 'arr';
        const expanded = branch && open.has(n.path);
        return (
          <div className="node" key={n.path} role="treeitem" aria-expanded={branch ? expanded : undefined}>
            <button className={`twisty ${branch ? '' : 'leaf'}`} onClick={() => branch && toggle(n.path)} aria-label={branch ? `${expanded ? 'Collapse' : 'Expand'} ${n.key}` : undefined} tabIndex={branch ? 0 : -1}>
              {expanded ? '▼' : '▶'}
            </button>
            <span className="k">{n.key}</span>
            {'text' in n ? <span className={`val ${n.kind === 'num' ? 'n' : 's'}`}>{n.text}</span> : <span className="hint">{n.hint}</span>}
            {expanded && branch && (
              <div className="children" role="group">
                <Tree nodes={n.children} open={open} toggle={toggle} />
              </div>
            )}
          </div>
        );
      })}
    </>
  );
}

/** Raw Messages: topic selector bar, a one-line message summary, and the expandable message tree. */
export function InspectorPanel({ node }: PanelProps) {
  const store = useTelemetryStore();
  const [cfg, setCfg] = usePanelConfig(node, { topic: '' });
  const [open, setOpen] = useState<ReadonlySet<string>>(new Set(['header']));
  const [copied, setCopied] = useState(false);
  const copiedTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  useEffect(() => () => { if (copiedTimer.current) clearTimeout(copiedTimer.current); }, []);  // never touch state after unmount
  const tick = useTick(1000);
  const { names, topic, msg, rate } = useStore(
    (s) => {
      const names = s.topicNames();
      const sel = names.includes(cfg.topic) ? cfg.topic : (names[0] ?? '');
      return { names, topic: sel, msg: sel ? s.at(sel) : undefined, rate: sel ? s.rate(sel) : 0 };
    },
    [cfg.topic, tick],
  );

  const toggle = (p: string) =>
    setOpen((prev) => {
      const next = new Set(prev);
      if (!next.delete(p)) next.add(p);
      return next;
    });
  const neighbour = (dir: -1 | 1) => {
    const buf = store.buffer(topic)?.messages ?? [];
    const n = buf[(msg ? buf.indexOf(msg) : -1) + dir];
    if (n) store.seek(store.timeOf(n));
  };
  const copy = async () => {
    if (!msg) return;
    try {
      await navigator.clipboard.writeText(messageToJson(msg));
      setCopied(true);
      if (copiedTimer.current) clearTimeout(copiedTimer.current);
      copiedTimer.current = setTimeout(() => setCopied(false), 1200);
    } catch {
      /* clipboard unavailable (insecure context / denied): nothing to do */
    }
  };

  if (names.length === 0) return <Empty>No topics yet. Connect to a Studio server to see messages.</Empty>;
  return (
    <div className="panel inspector">
      <div className="inspector-head">
        <button className="icon" onClick={() => neighbour(-1)} aria-label="Previous message" title="Previous message on this topic">
          ‹
        </button>
        <select aria-label="Topic" value={topic} onChange={(e) => setCfg({ topic: e.target.value })}>
          {names.map((n) => (
            <option key={n}>{n}</option>
          ))}
        </select>
        <button className="icon" onClick={() => neighbour(1)} aria-label="Next message" title="Next message on this topic">
          ›
        </button>
      </div>
      {msg ? (
        <>
          <div className="inspector-meta">
            <span className="schema">{msg.schema}</span>
            <span className="dim" title={`${rate.toFixed(1)} Hz`}>
              @ {nsStamp(msg.timestampNs)}
            </span>
            <span className="tag">{sourceOf(msg) === 'simulated' ? 'SIM' : sourceOf(msg).toUpperCase()}</span>
            <button onClick={() => void copy()} aria-label="Copy message">
              {copied ? 'Copied' : 'Copy msg'}
            </button>
          </div>
          <div className="tree" role="tree" aria-label="Message">
            <Tree nodes={messageTree(msg)} open={open} toggle={toggle} />
          </div>
        </>
      ) : (
        <Empty>No message at the cursor on this topic.</Empty>
      )}
    </div>
  );
}
