import { describe, expect, it } from 'vitest';
import { decodeFrame, encodeFrame, FrameType, makeFrame } from './frame';
import { decodeMessage, encodeMessage } from './message';
import { cloud, gps, msg, T0 } from '../test/fixtures';

describe('Frame', () => {
  it('round-trips every field', () => {
    const f = makeFrame(FrameType.command, {
      requestId: 0x0102030405060708n,
      topic: 'drone-1',
      text: 'gps_dropout',
      body: new TextEncoder().encode('seconds=5'),
    });
    const back = decodeFrame(encodeFrame(f));
    expect(back).not.toBeNull();
    expect({ ...back!, body: Array.from(back!.body) }).toEqual({ ...f, body: Array.from(f.body) });
  });

  it('encodes the device-management frames with the type numbers the C++ gateway assigns (24 create, 25 remove)', () => {
    expect(FrameType.createDevice).toBe(24);
    expect(FrameType.removeDevice).toBe(25);
    for (const t of [FrameType.createDevice, FrameType.removeDevice]) {
      const f = makeFrame(t, { requestId: 9n, topic: 'rover-2', text: 'rover', body: new TextEncoder().encode('seed=1') });
      const bytes = encodeFrame(f);
      expect(bytes[3]).toBe(t);
      expect(decodeFrame(bytes)?.topic).toBe('rover-2');
    }
    const unknown = encodeFrame(makeFrame(FrameType.ack));
    unknown[3] = 30;
    expect(decodeFrame(unknown)).toBeNull();
  });

  it('matches the byte layout the C++ gateway uses (golden bytes)', () => {
    // "GW", v1, type=auth(6), request id 1, topic "", text "ab", body empty
    const golden = Uint8Array.from([
      0x47, 0x57, 1, 6, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 0x61, 0x62, 0, 0, 0, 0,
    ]);
    expect(decodeFrame(golden)?.text).toBe('ab');
    expect(Array.from(encodeFrame(makeFrame(FrameType.auth, { requestId: 1n, text: 'ab' })))).toEqual(Array.from(golden));
  });

  it('rejects truncation, trailing bytes, bad magic/version/type and bad UTF-8', () => {
    const good = encodeFrame(makeFrame(FrameType.subscribe, { topic: '/a/b', requestId: 9n }));
    for (let n = 0; n < good.length; n++) expect(decodeFrame(good.subarray(0, n))).toBeNull();
    expect(decodeFrame(Uint8Array.from([...good, 0]))).toBeNull();
    for (const [i, v] of [[0, 0x58], [2, 2], [3, 99], [3, 0]] as const) {
      const c = Uint8Array.from(good);
      c[i] = v;
      expect(decodeFrame(c)).toBeNull();
    }
    const badUtf8 = Uint8Array.from(good);
    badUtf8[12 + 4] = 0xff; // first byte of the topic
    expect(decodeFrame(badUtf8)).toBeNull();
  });

  it('survives every single-byte corruption without throwing', () => {
    const good = encodeFrame(makeFrame(FrameType.data, { topic: '/t', text: 'x', body: Uint8Array.from([1, 2, 3]) }));
    for (let i = 0; i < good.length; i++) {
      const c = Uint8Array.from(good);
      c[i] = (c[i] as number) ^ 0xff;
      expect(() => decodeFrame(c)).not.toThrow();
    }
  });
});

describe('Message', () => {
  it('round-trips structured fields, 64-bit timestamps, metadata and blobs', () => {
    const m = cloud(2, 5);
    m.metadata['k'] = 'v';
    m.fields['note'] = 'hi';
    m.receiveNs = T0 + 77n;
    m.sequence = 42n;
    const back = decodeMessage(encodeMessage(m));
    expect(back).not.toBeNull();
    expect(back!.timestampNs).toBe(m.timestampNs); // exact: bigint, no float rounding
    expect(back!.receiveNs).toBe(m.receiveNs);
    expect(back!.sequence).toBe(42n);
    expect(back!.fields).toEqual(m.fields);
    expect(back!.metadata).toEqual(m.metadata);
    expect(Array.from(back!.blob!)).toEqual(Array.from(m.blob!));
  });

  it('keeps doubles exact and ints as numbers', () => {
    const back = decodeMessage(encodeMessage(gps(1, 12.34567890123, -77.1)))!;
    expect(back.fields['latitude_deg']).toBe(12.34567890123);
    expect(back.fields['fix_type']).toBe(3);
  });

  it('rejects truncation, trailing bytes, bad magic and unknown tags', () => {
    const good = encodeMessage(gps(1));
    for (let n = 0; n < good.length; n++) expect(decodeMessage(good.subarray(0, n))).toBeNull();
    expect(decodeMessage(Uint8Array.from([...good, 0]))).toBeNull();
    const bad = Uint8Array.from(good);
    bad[0] = 0;
    expect(decodeMessage(bad)).toBeNull();
    for (let i = 0; i < good.length; i++) {
      const c = Uint8Array.from(good);
      c[i] = (c[i] as number) ^ 0xff;
      expect(() => decodeMessage(c)).not.toThrow();
    }
  });

  it('rejects an oversized blob length claim', () => {
    const m = encodeMessage(msg({ topic: '/t', schema: 'Generic', blob: Uint8Array.from([1, 2, 3, 4]) }));
    const c = Uint8Array.from(m);
    c[c.length - 4 - 4] = 0x7f; // high byte of the u32 blob length
    expect(decodeMessage(c)).toBeNull();
  });
});
