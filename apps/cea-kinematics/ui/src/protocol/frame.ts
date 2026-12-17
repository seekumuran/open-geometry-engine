// bb-gateway Frame (see include/blackbox/gateway/gateway.hpp). Big-endian, magic "GW", version 1.

export const FrameType = {
  subscribe: 1,
  unsubscribe: 2,
  publish: 3,
  listTopics: 4,
  data: 5,
  auth: 6,
  listDevices: 7,
  command: 8,
  devices: 9,
  topics: 10, // gateway -> client
  recordStart: 16,
  recordStop: 17,
  listRecordings: 18,
  recordings: 19, // gateway -> client
  openRecording: 20,
  closeRecording: 21,
  playback: 22,
  state: 23, // gateway -> client: mode / recording / playback state
  createDevice: 24, // topic = id, text = type, body = key=value lines (validated server side)
  removeDevice: 25,
  listGeometry: 26, // -> geometry (policy-checked, the caller's tenant only)
  geometry: 27, // gateway -> client: JSON {meshes: [...], ogen: {state, ...}}
  analyze: 28, // -> analysis: text 'live' (rolling window) or 'recording' (topic = session id)
  analysis: 29, // gateway -> client: JSON analysis report
  ack: 14,
  error: 15,
} as const;
export type FrameTypeValue = (typeof FrameType)[keyof typeof FrameType];

const VALID_TYPES = new Set<number>(Object.values(FrameType));
export const MAX_FRAME_BYTES = 80 * 1024 * 1024;
const MAX_STRING = 1 << 20;

export interface Frame {
  type: FrameTypeValue;
  requestId: bigint;
  topic: string;
  text: string;
  body: Uint8Array;
}

const enc = new TextEncoder();
const dec = new TextDecoder('utf-8', { fatal: true });

export function makeFrame(type: FrameTypeValue, init: Partial<Omit<Frame, 'type'>> = {}): Frame {
  return { type, requestId: 0n, topic: '', text: '', body: new Uint8Array(0), ...init };
}

export function encodeFrame(f: Frame): Uint8Array {
  const topic = enc.encode(f.topic);
  const text = enc.encode(f.text);
  const out = new Uint8Array(4 + 8 + 4 + topic.length + 4 + text.length + 4 + f.body.length);
  const v = new DataView(out.buffer);
  out[0] = 0x47; // G
  out[1] = 0x57; // W
  out[2] = 1;
  out[3] = f.type;
  v.setBigUint64(4, BigInt.asUintN(64, f.requestId));
  let o = 12;
  v.setUint32(o, topic.length);
  out.set(topic, (o += 4));
  v.setUint32((o += topic.length), text.length);
  out.set(text, (o += 4));
  v.setUint32((o += text.length), f.body.length);
  out.set(f.body, (o += 4));
  return out;
}

/** Strict decode: returns null for anything that is not exactly one well-formed frame. */
export function decodeFrame(bytes: Uint8Array): Frame | null {
  if (bytes.length < 24 || bytes.length > MAX_FRAME_BYTES) return null;
  if (bytes[0] !== 0x47 || bytes[1] !== 0x57 || bytes[2] !== 1) return null;
  const type = bytes[3] as number;
  if (!VALID_TYPES.has(type)) return null;
  const v = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const requestId = v.getBigUint64(4);
  let o = 12;
  const str = (): string | null => {
    if (o + 4 > bytes.length) return null;
    const n = v.getUint32(o);
    o += 4;
    if (n > MAX_STRING || o + n > bytes.length) return null;
    try {
      const s = dec.decode(bytes.subarray(o, o + n));
      o += n;
      return s;
    } catch {
      return null;
    }
  };
  const topic = str();
  const text = str();
  if (topic === null || text === null || o + 4 > bytes.length) return null;
  const bn = v.getUint32(o);
  o += 4;
  if (o + bn !== bytes.length) return null; // truncated or trailing bytes
  return { type: type as FrameTypeValue, requestId, topic, text, body: bytes.subarray(o) };
}
