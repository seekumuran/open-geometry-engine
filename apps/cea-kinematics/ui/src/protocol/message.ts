// robotics::Message wire format (see CEA-Kinematics-SWE/src/robotics/telemetry.cpp encode()).

export type FieldValue = null | number | bigint | string;

export interface Message {
  deviceId: string;
  topic: string;
  schema: string;
  frameId: string;
  timestampNs: bigint; // device measurement time, Unix ns
  receiveNs: bigint; // host arrival time
  sequence: bigint;
  fields: Record<string, FieldValue>;
  metadata: Record<string, string>;
  blob: Uint8Array | null;
}

const MAX_STRING = 1 << 20;
const MAX_ENTRIES = 1024;
const MAX_BLOB = 64 * 1024 * 1024;
const dec = new TextDecoder('utf-8', { fatal: true });
const enc = new TextEncoder();

class Reader {
  o = 0;
  ok = true;
  readonly v: DataView;
  constructor(readonly b: Uint8Array) {
    this.v = new DataView(b.buffer, b.byteOffset, b.byteLength);
  }
  need(n: number): boolean {
    if (this.o + n > this.b.length) this.ok = false;
    return this.ok;
  }
  u8(): number {
    if (!this.need(1)) return 0;
    return this.b[this.o++] as number;
  }
  u32(): number {
    if (!this.need(4)) return 0;
    const x = this.v.getUint32(this.o);
    this.o += 4;
    return x;
  }
  u64(): bigint {
    if (!this.need(8)) return 0n;
    const x = this.v.getBigUint64(this.o);
    this.o += 8;
    return x;
  }
  str(): string {
    const n = this.u32();
    if (!this.ok || n > MAX_STRING || !this.need(n)) {
      this.ok = false;
      return '';
    }
    try {
      const s = dec.decode(this.b.subarray(this.o, this.o + n));
      this.o += n;
      return s;
    } catch {
      this.ok = false;
      return '';
    }
  }
}

const MAX_SAFE = BigInt(Number.MAX_SAFE_INTEGER);

/** Strict decode; null on bad magic/version, truncation, trailing bytes, oversize or duplicate keys. */
export function decodeMessage(bytes: Uint8Array): Message | null {
  if (bytes.length < 3 || bytes[0] !== 0x52 || bytes[1] !== 0x4d || bytes[2] !== 1) return null;
  const r = new Reader(bytes);
  r.o = 3;
  const deviceId = r.str();
  const topic = r.str();
  const schema = r.str();
  const frameId = r.str();
  const timestampNs = BigInt.asIntN(64, r.u64());
  const receiveNs = BigInt.asIntN(64, r.u64());
  const sequence = r.u64();
  const nf = r.u32();
  if (!r.ok || nf > MAX_ENTRIES) return null;
  const fields: Record<string, FieldValue> = Object.create(null) as Record<string, FieldValue>;
  for (let i = 0; i < nf && r.ok; i++) {
    const k = r.str();
    const tag = r.u8();
    let val: FieldValue;
    switch (tag) {
      case 0:
        val = null;
        break;
      case 1: {
        const x = BigInt.asIntN(64, r.u64());
        val = x <= MAX_SAFE && x >= -MAX_SAFE ? Number(x) : x;
        break;
      }
      case 2: {
        if (!r.need(8)) return null;
        val = r.v.getFloat64(r.o);
        r.o += 8;
        break;
      }
      case 3:
        val = r.str();
        break;
      default:
        return null;
    }
    if (!r.ok || k in fields) return null;
    fields[k] = val;
  }
  const nm = r.u32();
  if (!r.ok || nm > MAX_ENTRIES) return null;
  const metadata: Record<string, string> = Object.create(null) as Record<string, string>;
  for (let i = 0; i < nm && r.ok; i++) {
    const k = r.str();
    const val = r.str();
    if (!r.ok || k in metadata) return null;
    metadata[k] = val;
  }
  const hasBlob = r.u8();
  if (!r.ok || hasBlob > 1) return null;
  let blob: Uint8Array | null = null;
  if (hasBlob === 1) {
    const n = r.u32();
    if (!r.ok || n > MAX_BLOB || !r.need(n)) return null;
    blob = bytes.subarray(r.o, r.o + n);
    r.o += n;
  }
  if (!r.ok || r.o !== bytes.length) return null;
  return { deviceId, topic, schema, frameId, timestampNs, receiveNs, sequence, fields, metadata, blob };
}

/** Encoder (used by tests and a future recorder/publisher); mirrors encode() in telemetry.cpp. */
export function encodeMessage(m: Message): Uint8Array {
  const parts: number[] = [];
  const bytes = (b: Uint8Array) => {
    for (const x of b) parts.push(x); // not push(...b): a real point cloud (hundreds of KB) overflows the argument limit
  };
  const u32 = (n: number) => parts.push((n >>> 24) & 255, (n >>> 16) & 255, (n >>> 8) & 255, n & 255);
  const u64 = (n: bigint) => {
    const x = BigInt.asUintN(64, n);
    for (let s = 56n; s >= 0n; s -= 8n) parts.push(Number((x >> s) & 255n));
  };
  const str = (s: string) => {
    const e = enc.encode(s);
    u32(e.length);
    bytes(e);
  };
  parts.push(0x52, 0x4d, 1);
  str(m.deviceId);
  str(m.topic);
  str(m.schema);
  str(m.frameId);
  u64(m.timestampNs);
  u64(m.receiveNs);
  u64(m.sequence);
  const keys = Object.keys(m.fields).sort();
  u32(keys.length);
  for (const k of keys) {
    str(k);
    const v = m.fields[k] as FieldValue;
    if (v === null) parts.push(0);
    else if (typeof v === 'bigint') (parts.push(1), u64(v));
    else if (typeof v === 'string') (parts.push(3), str(v));
    else if (Number.isInteger(v)) (parts.push(1), u64(BigInt(v)));
    else {
      parts.push(2);
      const d = new DataView(new ArrayBuffer(8));
      d.setFloat64(0, v);
      bytes(new Uint8Array(d.buffer));
    }
  }
  const mk = Object.keys(m.metadata).sort();
  u32(mk.length);
  for (const k of mk) (str(k), str(m.metadata[k] as string));
  if (m.blob) {
    parts.push(1);
    u32(m.blob.length);
    bytes(m.blob);
  } else parts.push(0);
  return Uint8Array.from(parts);
}
