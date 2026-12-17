import { describe, expect, it } from 'vitest';
import { analysisReport } from '../test/fixtures';
import { anomalyTotal, compareReports, fmt, parseAnalysisReport, pct, severityCounts } from './analysis';

const parse = (o: Record<string, unknown>) => parseAnalysisReport(JSON.stringify(o));

describe('parseAnalysisReport', () => {
  it('accepts the documented shape and keeps nulls as nulls', () => {
    const r = parse(analysisReport());
    expect(r).not.toBeNull();
    expect(r!.anomalies[1]!.expected_lo).toBeNull();
    expect(r!.channels[0]!.spark).toEqual([1, 2, null, 3, 4]);
    expect(severityCounts(r!)).toEqual({ info: 0, warning: 1, critical: 1 });
    expect(anomalyTotal(r!)).toBe(2);
  });

  it('refuses anything else whole: bad JSON, wrong version or mode, unknown severity, wrong types, missing sections', () => {
    expect(parseAnalysisReport('not json')).toBeNull();
    expect(parseAnalysisReport('[]')).toBeNull();
    expect(parse(analysisReport({ version: 2 }))).toBeNull();
    expect(parse(analysisReport({ mode: 'sideways' }))).toBeNull();
    expect(parse(analysisReport({ messages: '120' }))).toBeNull();
    expect(parse(analysisReport({ channels: {} }))).toBeNull();
    expect(parse(analysisReport({ devices: [1] }))).toBeNull();
    const bad = analysisReport();
    (bad['anomalies'] as Record<string, unknown>[])[0]!['severity'] = 'catastrophic';
    expect(parse(bad)).toBeNull();
    const missing = analysisReport();
    delete missing['geometry'];
    expect(parse(missing)).toBeNull();
    expect(parse(analysisReport({ anomalies: new Array(5001).fill({}) }))).toBeNull();
  });
});

describe('formatting', () => {
  it('shows null and non-finite as a dash, trims precision and switches to exponents at the extremes', () => {
    expect(fmt(null)).toBe('–');
    expect(fmt(undefined)).toBe('–');
    expect(fmt(Number.NaN)).toBe('–');
    expect(fmt(0)).toBe('0');
    expect(fmt(3.14159265)).toBe('3.142');
    expect(fmt(12345678)).toBe('1.23e+7');
    expect(fmt(0.0000123)).toBe('1.23e-5');
    expect(pct(0.9)).toBe('90.0%');
    expect(pct(null)).toBe('–');
  });
});

describe('compareReports', () => {
  it('computes b - a for matching metrics, marks estimates, and tolerates devices or topics present on one side only', () => {
    const base = analysisReport();
    const dev0 = (base['devices'] as Record<string, unknown>[])[0]!;
    const a = parse(base)!;
    const b = parse(
      analysisReport({
        source: 'rec-b',
        messages: 150,
        devices: [{ ...dev0, availability: 0.95, collisions: 1, fault_count: 0 }, { ...dev0, id: 'drone-9' }],
        anomalies: [],
        anomaly_counts: {},
      }),
    )!;
    const rows = compareReports(a, b);
    const by = (l: string) => rows.find((r) => r.label === l)!;
    expect(by('messages')).toMatchObject({ a: 120, b: 150, delta: 30 });
    expect(by('anomalies (all)')).toMatchObject({ a: 2, b: 0, delta: -2 });
    expect(by('critical anomalies').delta).toBe(-1);
    expect(by('rover-1 availability').delta).toBeCloseTo(0.05);
    expect(by('rover-1 collisions').delta).toBe(-2);
    expect(by('rover-1 sensor stability').estimate).toBe(true);
    expect(by('rover-1 availability').estimate).toBe(false);
    expect(by('drone-9 faults')).toMatchObject({ a: null, b: 1, delta: null }); // only in b: no invented change
    expect(by('/drone-1/imu messages lost').delta).toBe(0);
  });
});
