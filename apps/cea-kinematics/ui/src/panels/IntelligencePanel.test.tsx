import { act, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { parseAnalysisReport } from '../lib/analysis';
import { CommandContext, RecordingContext, type CommandApi, type RecordingApi } from '../store/useStore';
import { analysisReport } from '../test/fixtures';
import { IntelligencePanel } from './IntelligencePanel';

const report = (o: Record<string, unknown> = {}) => parseAnalysisReport(JSON.stringify(analysisReport(o)))!;
const SESSIONS = [
  { id: 'rec-a', label: 'first', tenant: 't', created_unix_ms: 0, start_ns: '0', end_ns: '1', message_count: 120, dropped: 0, file_bytes: 4096, version: 1, state: 'finalized', gaps: 0 },
  { id: 'rec-b', label: '', tenant: 't', created_unix_ms: 0, start_ns: '0', end_ns: '1', message_count: 150, dropped: 0, file_bytes: 5000, version: 1, state: 'finalized', gaps: 0 },
];

describe('IntelligencePanel', () => {
  let analyze: ReturnType<typeof vi.fn>;
  const mount = (commands: Partial<CommandApi> | null = { analyze }) =>
    render(
      <CommandContext.Provider value={commands as unknown as CommandApi}>
        <RecordingContext.Provider value={{ list: async () => ({ ok: true, sessions: SESSIONS, text: '' }) } as unknown as RecordingApi}>
          <IntelligencePanel />
        </RecordingContext.Provider>
      </CommandContext.Provider>,
    );
  const settle = () =>
    act(async () => {
      await Promise.resolve();
      await Promise.resolve();
    });

  beforeEach(() => {
    vi.useFakeTimers({ shouldAdvanceTime: true });
    analyze = vi.fn(async (kind: string, id?: string) => ({ ok: true, report: report(kind === 'live' ? { mode: 'live', source: 'studio' } : { source: id ?? '' }), text: '' }));
  });
  afterEach(() => vi.useRealTimers());

  it('says so when the server offers no analysis', () => {
    mount({});
    expect(screen.getByText(/not available on this server/i)).toBeTruthy();
  });

  it('analyses live telemetry on open and refreshes on a timer, labelling it live', async () => {
    mount();
    await settle();
    expect(analyze).toHaveBeenCalledWith('live');
    expect(screen.getByText(/live window/i)).toBeTruthy();
    expect(screen.getByLabelText('Analysis summary')).toBeTruthy();
    await act(async () => {
      await vi.advanceTimersByTimeAsync(3100);
    });
    expect(analyze.mock.calls.filter((c) => c[0] === 'live').length).toBeGreaterThanOrEqual(2);
    fireEvent.click(screen.getByLabelText('Auto refresh')); // stops the timer
    const n = analyze.mock.calls.length;
    await act(async () => {
      await vi.advanceTimersByTimeAsync(7000);
    });
    expect(analyze.mock.calls.length).toBe(n);
  });

  it('lists anomalies with measured value, expected range and explanation, and statistics with estimates marked', async () => {
    mount();
    await settle();
    fireEvent.click(screen.getByRole('tab', { name: 'Anomalies' }));
    const t = screen.getByRole('table', { name: 'Anomalies' });
    expect(within(t).getByText('sudden_deviation')).toBeTruthy();
    expect(within(t).getByText('critical')).toBeTruthy();
    expect(within(t).getByText(/40 robust deviations/)).toBeTruthy();
    expect(within(t).getByText('19 … 21')).toBeTruthy();
    expect(within(t).getByText('≤ 0')).toBeTruthy(); // a one-sided expectation
    fireEvent.click(screen.getByRole('tab', { name: 'Channels' }));
    const c = screen.getByRole('table', { name: 'Channel statistics' });
    expect(within(c).getByText('imu.ax')).toBeTruthy();
    expect(within(c).getAllByText(/est\./).length).toBeGreaterThan(0);
    fireEvent.click(screen.getByRole('tab', { name: 'Reliability' }));
    expect(within(screen.getByRole('table', { name: 'Device reliability' })).getByText('90.0%')).toBeTruthy();
    fireEvent.click(screen.getByRole('tab', { name: 'Telemetry' }));
    expect(within(screen.getByRole('table', { name: 'Telemetry delivery' })).getByText('98.0%')).toBeTruthy();
  });

  it('analyses a chosen recording separately from live, and compares two recordings', async () => {
    mount();
    await settle();
    fireEvent.click(screen.getByRole('button', { name: 'Recording' }));
    await settle();
    fireEvent.change(screen.getByLabelText('Recording to analyze'), { target: { value: 'rec-a' } });
    await act(async () => {
      fireEvent.click(screen.getByRole('button', { name: 'Analyze' }));
    });
    await settle();
    expect(analyze).toHaveBeenCalledWith('recording', 'rec-a');
    expect(screen.getByLabelText('Analysis summary')).toBeTruthy();
    fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
    await act(async () => {
      fireEvent.change(screen.getByLabelText('Recording to compare with'), { target: { value: 'rec-b' } });
    });
    await settle();
    expect(analyze).toHaveBeenCalledWith('recording', 'rec-b');
    expect(within(screen.getByRole('table', { name: 'Session comparison' })).getByText('messages')).toBeTruthy();
    // back to Live: live data again; the recording results are kept apart
    fireEvent.click(screen.getByRole('button', { name: 'Live' }));
    await settle();
    expect(screen.getByText(/live window/i)).toBeTruthy();
  });

  it('shows a refusal as an alert and keeps working', async () => {
    analyze.mockImplementation(async (kind: string) => (kind === 'recording' ? { ok: false, report: null, text: 'not found' } : { ok: true, report: report({ mode: 'live' }), text: '' }));
    mount();
    await settle();
    fireEvent.click(screen.getByRole('button', { name: 'Recording' }));
    await settle();
    fireEvent.change(screen.getByLabelText('Recording to analyze'), { target: { value: 'rec-b' } });
    await act(async () => {
      fireEvent.click(screen.getByRole('button', { name: 'Analyze' }));
    });
    await settle();
    expect(screen.getByRole('alert').textContent).toMatch(/rec-b: not found/);
  });
});
