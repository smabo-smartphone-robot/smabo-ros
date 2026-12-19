import { describe, it, expect, vi, beforeEach, afterEach } from 'vitest';

const publish = vi.fn();
vi.mock('./ros', () => ({ rosClient: { publish } }));
const { stopExecution } = await import('./stopExecution');

describe('stopExecution', () => {
  beforeEach(() => { vi.useFakeTimers(); publish.mockClear(); });
  afterEach(() => { vi.useRealTimers(); });

  it('tells MoveIt to stop at once, and again until the goal has ended', () => {
    const gaveUp = vi.fn();
    const ended = stopExecution(gaveUp);
    expect(publish.mock.calls).toEqual([['/trajectory_execution_event', { data: 'stop' }]]);
    vi.advanceTimersByTime(300);
    expect(publish).toHaveBeenCalledTimes(4);
    ended();
    vi.advanceTimersByTime(10000);
    expect(publish).toHaveBeenCalledTimes(4);   // must not stop the next trajectory
    expect(gaveUp).not.toHaveBeenCalled();
  });

  it('gives up when the goal never ends (the connection is gone)', () => {
    const gaveUp = vi.fn();
    stopExecution(gaveUp);
    vi.advanceTimersByTime(5000);
    expect(gaveUp).toHaveBeenCalledTimes(1);
    const sent = publish.mock.calls.length;
    vi.advanceTimersByTime(10000);
    expect(publish).toHaveBeenCalledTimes(sent);
  });
});
