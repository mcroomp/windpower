import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CsvPanel } from "../src/csv-panel";
import type { CsvReadOptions } from "../src/api";
import { csvAxisRange } from "../src/csv-chart";
import { CSV_INPUTS, CsvCalibration, CsvModel, csvSample, csvSeries, type CsvInput, type CsvSample } from "../src/csv-model";
import type { CsvReading, CsvStatus, DiagnosticBatch, DiagnosticRecord, ExperimentInfo } from "../src/types";

class Element extends EventTarget {
  innerHTML = "";
  textContent = "";
  hidden = false;
  children: Element[] = [];
  attributes = new Map<string, string>();
  classList = { toggle: vi.fn() };
  append(...children: Element[]): void { this.children.push(...children); }
  replaceChildren(...children: Element[]): void { this.children = children; }
  setAttribute(name: string, value: string): void { this.attributes.set(name, value); }
}

const empty: CsvStatus = { available: true, columns: [], rows_received: 0, latest: null, recent: [] };
const reading: CsvReading = {
  source: "bench.temperature", filename: "bench.csv", received_time_ns: 1_000_000_000,
  sample_time_ns: 1_000_000_000, time_quality: "estimated", clock_epoch: 0,
  sequence: 8, source_sequence: 42, values: { input: "B2", raw: 40, gain: 32 },
};
const populated: CsvStatus = {
  available: true, columns: ["input", "raw", "gain"], rows_received: 10,
  latest: reading, recent: [
    { ...reading, values: { input: "A1", raw: -12.5, gain: 64 } },
    { ...reading, values: { input: "A2", raw: -20, gain: 32 } },
    { ...reading, values: { input: "B1", raw: 30, gain: 64 } },
    reading,
  ],
};
const EXPERIMENT: ExperimentInfo = {
  id: "experiment-1", run_id: "run-1", name: "Strain", description: "", directory: "experiment",
  start_cursor: "v1:1", started_at_ns: 10e9, elapsed_ns: 600e9, telemetry_profile: "wifi",
  snapshot: { state: "complete", error: null, scripts: [], parameter_count: 1, completed_at_ns: 11e9 },
  clock_sync: { state: "synchronized", server: "test", offset_ns: 0, round_trip_ns: 1, stratum: 2, synchronized_at_ns: 10e9 },
};

function setup(initial: CsvStatus = empty, canvasWidth = 800) {
  const state = new Element();
  const rows = new Element();
  const timing = new Element();
  const zero = new Element();
  const zeroButton = Object.assign(new Element(), { disabled: false });
  const clearZero = Object.assign(new Element(), { disabled: false });
  const context = {
    strokeStyle: "", lineWidth: 1,
    setTransform: vi.fn(), clearRect: vi.fn(), fillText: vi.fn(), setLineDash: vi.fn(),
    beginPath: vi.fn(), moveTo: vi.fn(), lineTo: vi.fn(), stroke: vi.fn(), fillRect: vi.fn(),
    save: vi.fn(), restore: vi.fn(), rect: vi.fn(), clip: vi.fn(),
    measureText: vi.fn((text: string) => ({ width: text.length * 10 })),
  };
  const canvas = Object.assign(new Element(), { clientWidth: canvasWidth, getContext: () => context });
  const elements = new Map([
    ['[data-csv="state"]', state], ['[data-csv="rows"]', rows],
    ...CSV_INPUTS.map((input): [string, Element] => [`[data-csv="chart-${input}"]`, canvas]),
    ['[data-csv="timing"]', timing], ['[data-csv="zero"]', zero],
    ['[data-csv="zero-button"]', zeroButton], ['[data-csv="clear-zero"]', clearZero],
  ]);
  const root = Object.assign(new Element(), {
    querySelector: (selector: string) => elements.get(selector),
  });
  const button = new Element();
  vi.stubGlobal("document", {
    createElement: (tag: string) => tag === "section" ? root : tag === "button" ? button : new Element(),
  });
  vi.stubGlobal("window", { devicePixelRatio: 2 });
  vi.stubGlobal("ResizeObserver", class {
    observe = vi.fn();
    disconnect = vi.fn();
  });
  const api = {
    experiment: vi.fn<() => Promise<ExperimentInfo | null>>(async () => null),
    csvStatus: vi.fn(async (_signal?: AbortSignal) => initial),
    serviceStatus: vi.fn(async (_signal?: AbortSignal) => ({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:0",
    })),
    csvSamples: vi.fn(async (_options: CsvReadOptions, _signal?: AbortSignal): Promise<DiagnosticBatch> =>
      ({ records: [], next_cursor: "v1:0" })),
  };
  const onError = vi.fn();
  const panel = new CsvPanel(
    document.createElement("button"), document.createElement("section"), api, onError,
  );
  return { panel, api, onError, root, button, state, rows, timing, zero, zeroButton, clearZero, context };
}

beforeEach(() => {
  vi.useFakeTimers();
  vi.setSystemTime(0);
});
afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

describe("CSV pane", () => {
  it("limits the axis using raw-reading magnitudes and marks clipped readings and means at the edges", async () => {
    const { panel, api, context } = setup(populated);
    const records = Array.from({ length: 40 }, (_, index) => event(index + 1, index / 10, {
      values: { input: "A1", raw: index === 10 ? 1e6 : index === 20 ? -1e6 : 1 },
    }));
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:40",
    });
    api.csvSamples.mockResolvedValue({ records, next_cursor: "v1:40" });
    await vi.advanceTimersByTimeAsync(0);
    expect(context.fillText).toHaveBeenCalledWith("P95: ±1 | 2 clipped", 56, expect.any(Number));
    const [, top, , height] = context.rect.mock.calls.at(-1)!;
    const markers = context.fillRect.mock.calls.filter(([, , width]) => width === 4);
    expect(markers.length).toBeGreaterThan(2);
    expect(markers.some(([, y]) => y === top)).toBe(true);
    expect(markers.some(([, y]) => y === top + height - 4)).toBe(true);
    expect(context.clip).toHaveBeenCalled();
    expect(context.restore).toHaveBeenCalledTimes(context.save.mock.calls.length);
    expect(records[10]!.data.fields.values).toEqual({ input: "A1", raw: 1e6 });
    panel.dispose();
  });

  it("recovers experiment zeros outside the rolling history and labels channels without a baseline", async () => {
    vi.setSystemTime(3_600_000);
    const { panel, api, rows, zero, timing, context } = setup({
      ...populated,
      latest: { ...reading, values: { input: "A1", raw: 110 } },
      recent: [{ ...reading, values: { input: "B1", raw: 900 } }],
    });
    api.experiment.mockResolvedValue(EXPERIMENT);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:8",
    });
    api.csvSamples.mockImplementation(async ({ window }) => ({
      records: "sinceNs" in window
        ? [event(2, 10, { values: { input: "A1", raw: 100 } }), event(3, 14.9, { values: { input: "A1", raw: 104 } })]
        : [event(7, 608, { values: { input: "A1", raw: 110 } }), event(8, 609, { values: { input: "B1", raw: 900 } })],
      next_cursor: "v1:8",
    }));
    await vi.advanceTimersByTimeAsync(0);
    expect(api.csvSamples).toHaveBeenCalledWith({
      after: "v1:1", source: reading.source, limit: 1000, window: { sinceNs: 10e9, untilNs: 15e9 },
    }, expect.any(AbortSignal));
    expect(rows.children[0]!.children[1]!.children.map((row) => row.children.map((cell) => cell.textContent)))
      .toEqual([["A1", "110", "8"], ["B1", "900", "No baseline samples"]]);
    expect(zero.textContent).toContain("A1: 2 samples");
    expect(zero.textContent).toContain("B1: no baseline samples");
    expect(timing.textContent).toContain("2 retained samples");
    expect(context.fillText).toHaveBeenCalledWith("B1: no baseline samples in the first 5 seconds", expect.any(Number), expect.any(Number));
    const calls = api.csvSamples.mock.calls.length;
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples).toHaveBeenCalledTimes(calls);
    panel.dispose();
  });

  it("waits for the full five seconds and resets zero for the next experiment", async () => {
    const { panel, api, rows, zero, timing } = setup({
      ...populated, recent: [], latest: { ...reading, values: { input: "A1", raw: 110 } },
    });
    api.experiment.mockResolvedValue({ ...EXPERIMENT, elapsed_ns: 2e9 });
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:3",
    });
    api.csvSamples.mockResolvedValue({
      records: [event(2, 10, { values: { input: "A1", raw: 100 } }), event(3, 11, { values: { input: "A1", raw: 104 } })],
      next_cursor: "v1:3",
    });
    await vi.advanceTimersByTimeAsync(0);
    const cells = () => rows.children[0]!.children[1]!.children[0]!.children.map((cell) => cell.textContent);
    expect(cells()).toEqual(["A1", "110", "Calibrating"]);
    expect(zero.textContent).toContain("3 seconds remaining");
    api.experiment.mockResolvedValue({ ...EXPERIMENT, elapsed_ns: 5e9 });
    await vi.advanceTimersByTimeAsync(1000);
    expect(cells()).toEqual(["A1", "110", "8"]);
    api.experiment.mockResolvedValue({
      ...EXPERIMENT, id: "experiment-2", started_at_ns: 5e9, elapsed_ns: 6e9, start_cursor: "v1:4",
    });
    api.csvStatus.mockResolvedValue({
      ...populated, recent: [], latest: { ...reading, values: { input: "A1", raw: 510 } },
    });
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:7",
    });
    api.csvSamples.mockResolvedValue({
      records: [event(5, 5, { values: { input: "A1", raw: 500 } }), event(6, 9.9, { values: { input: "A1", raw: 504 } })],
      next_cursor: "v1:7",
    });
    await vi.advanceTimersByTimeAsync(1000);
    expect(cells()).toEqual(["A1", "510", "8"]);
    expect(timing.textContent).toContain("2 retained samples");
    expect(api.csvSamples).toHaveBeenCalledWith({
      after: "v1:4", source: reading.source, limit: 1000, window: { sinceNs: 5e9, untilNs: 10e9 },
    }, expect.any(AbortSignal));
    panel.dispose();
  });

  it("zeroes outside experiments from the last five seconds already received, then clears or yields to an experiment", async () => {
    vi.setSystemTime(100_000);
    const { panel, api, rows, zero, zeroButton, clearZero, onError } = setup({
      ...populated, recent: [], latest: { ...reading, values: { input: "A1", raw: 110 } },
    });
    zeroButton.dispatchEvent(new Event("click"));
    expect(onError).toHaveBeenCalledWith("Cannot zero strain gauges: no CSV samples have been received");
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:3",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: [
        event(1, 94.8, { values: { input: "A1", raw: 1000 } }),
        event(2, 96, { values: { input: "A1", raw: 100 } }),
        event(3, 99.9, { values: { input: "A1", raw: 104 } }),
      ],
      next_cursor: "v1:3",
    });
    await vi.advanceTimersByTimeAsync(0);
    const cells = () => rows.children[0]!.children[1]!.children[0]!.children.map((cell) => cell.textContent);
    expect(cells()).toEqual(["A1", "110"]);
    expect(clearZero.hidden).toBe(true);
    const calls = api.csvSamples.mock.calls.length;
    zeroButton.dispatchEvent(new Event("click"));
    expect(api.csvSamples).toHaveBeenCalledTimes(calls);
    expect(cells()).toEqual(["A1", "110", "8"]);
    expect(zero.textContent).toContain("Manually zeroed from the last 5 seconds received | A1: 2 samples | A2: no baseline samples");
    expect(clearZero.hidden).toBe(false);
    await vi.advanceTimersByTimeAsync(1000);
    expect(cells()).toEqual(["A1", "110", "8"]);
    clearZero.dispatchEvent(new Event("click"));
    expect(cells()).toEqual(["A1", "110"]);
    zeroButton.dispatchEvent(new Event("click"));
    api.csvSamples.mockResolvedValue({ records: [], next_cursor: "v1:3" });
    api.experiment.mockResolvedValue({ ...EXPERIMENT, elapsed_ns: 1e9 });
    await vi.advanceTimersByTimeAsync(1000);
    expect(zeroButton.hidden).toBe(true);
    expect(cells()).toEqual(["A1", "110", "Calibrating"]);
    api.experiment.mockResolvedValue(null);
    await vi.advanceTimersByTimeAsync(1000);
    expect(zeroButton.hidden).toBe(false);
    expect(cells()).toEqual(["A1", "110"]);
    expect(onError).toHaveBeenCalledTimes(1);
    panel.dispose();
  });

  it("shares the bounded journal-page budget between calibration and graph history", async () => {
    const { panel, api } = setup(populated);
    api.experiment.mockResolvedValue(EXPERIMENT);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:50",
    });
    api.csvSamples.mockImplementation(async ({ after }) => ({
      records: [], next_cursor: `v1:${Number(after.slice(3)) + 1}`,
    }));
    await vi.advanceTimersByTimeAsync(0);
    expect(api.csvSamples).toHaveBeenCalledTimes(32);
    expect(api.csvSamples.mock.calls.every(([options]) => "sinceNs" in options.window)).toBe(true);
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples).toHaveBeenCalledTimes(64);
    expect(api.csvSamples.mock.calls.some(([options]) => "lastMs" in options.window)).toBe(true);
    panel.dispose();
  });

  it("plots only the last five minutes and ages out samples without new uploads", async () => {
    vi.setSystemTime(600_000);
    const { panel, api, timing, context, state } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:3",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: [event(1, 100), event(2, 299.5), event(3, 300)], next_cursor: "v1:3",
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(timing.textContent).toContain("1 retained samples in the last 5 minutes");
    expect(context.fillRect).toHaveBeenCalledTimes(2);
    await vi.advanceTimersByTimeAsync(1000);
    expect(timing.textContent).toBe("No CSV samples in the last 5 minutes");
    expect(api.csvSamples).toHaveBeenCalledTimes(1);
    expect(state.textContent).toContain("Rows received: 10");
    panel.dispose();
  });

  it("appears on received data and combines alternating rows into three latest input values", async () => {
    const { panel, root, button, rows, state, api } = setup();
    await vi.advanceTimersByTimeAsync(0);
    expect(button.hidden).toBe(true);
    expect(root.hidden).toBe(true);
    api.csvStatus.mockResolvedValue(populated);
    await vi.advanceTimersByTimeAsync(1000);
    expect(button.hidden).toBe(false);
    expect(root.hidden).toBe(false);
    expect(button.attributes.get("aria-pressed")).toBe("true");
    const table = rows.children[0]!;
    expect(table.children[0]!.children[0]!.children.map((cell) => cell.textContent))
      .toEqual(["Field", "Latest value"]);
    expect(table.children[1]!.children.map((row) => row.children.map((cell) => cell.textContent)))
      .toEqual([["A1", "-12.5"], ["A2", "-20"], ["B1", "30"]]);
    expect(table.children[1]!.children[0]!.children[1]!.innerHTML).toBe("");
    expect(state.textContent).toContain("Rows received: 10");
    expect(state.textContent).toContain("last received");
    button.dispatchEvent(new Event("click"));
    await vi.advanceTimersByTimeAsync(1000);
    expect(root.hidden).toBe(true);
    expect(button.attributes.get("aria-pressed")).toBe("false");
    panel.dispose();
  });

  it("updates latest values and total count rather than showing the recent-row history", async () => {
    const { panel, api, rows, state } = setup(populated);
    await vi.advanceTimersByTimeAsync(0);
    api.csvStatus.mockResolvedValue({
      ...populated, rows_received: 300,
      latest: { ...reading, values: { input: "B1", raw: 12, gain: 64 } },
    });
    await vi.advanceTimersByTimeAsync(1000);
    const fields = rows.children[0]!.children[1]!.children;
    expect(fields.map((row) => row.children.map((cell) => cell.textContent)))
      .toEqual([["A1", "-12.5"], ["A2", "-20"], ["B1", "12"]]);
    expect(state.textContent).toContain("Rows received: 300");
    panel.dispose();
  });

  it("retains old rows with an explicit error on fetch failure and recovers", async () => {
    const { panel, rows, state, api, onError } = setup(populated);
    await vi.advanceTimersByTimeAsync(0);
    const table = rows.children[0];
    api.csvStatus.mockRejectedValue(new Error("network down"));
    await vi.advanceTimersByTimeAsync(2000);
    expect(state.textContent).toBe("CSV data unavailable: network down");
    expect(rows.children[0]).toBe(table);
    expect(onError).toHaveBeenCalledTimes(1);
    api.csvStatus.mockResolvedValue(populated);
    await vi.advanceTimersByTimeAsync(1000);
    expect(state.textContent).toContain("bench.temperature");
    expect(state.classList.toggle).toHaveBeenLastCalledWith("error", false);
    api.csvStatus.mockResolvedValue({ ...empty, available: false });
    await vi.advanceTimersByTimeAsync(1000);
    expect(rows.children).toEqual([]);
    panel.dispose();
  });

  it("serializes polling and ignores a pending result after disposal", async () => {
    const { panel, api, root, button } = setup();
    await vi.advanceTimersByTimeAsync(0);
    let finish!: (value: CsvStatus) => void;
    api.csvStatus.mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
    await vi.advanceTimersByTimeAsync(5000);
    expect(api.csvStatus).toHaveBeenCalledTimes(2);
    const signal = api.csvStatus.mock.lastCall?.[0];
    panel.dispose();
    expect(signal?.aborted).toBe(true);
    finish(populated);
    await vi.advanceTimersByTimeAsync(5000);
    expect(api.csvStatus).toHaveBeenCalledTimes(2);
    expect(root.hidden).toBe(true);
    expect(button.hidden).toBe(true);
  });

  it("consumes every journal page including empty advancing pages and redraws live before later pages finish", async () => {
    const { panel, api, timing, context } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:12",
    });
    let finish!: (batch: DiagnosticBatch) => void;
    api.csvSamples
      .mockResolvedValueOnce({ records: [event(1, 0), event(2, 0.1)], next_cursor: "v1:2" })
      .mockResolvedValueOnce({ records: [], next_cursor: "v1:7" })
      .mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
    await vi.advanceTimersByTimeAsync(0);
    expect(timing.textContent).toContain("2 retained samples");
    expect(context.lineTo).toHaveBeenCalled();
    expect(api.csvSamples.mock.calls.map(([options]) => options.after)).toEqual(["v1:0", "v1:2", "v1:7"]);
    finish({ records: Array.from({ length: 5 }, (_, i) => event(i + 8, i / 10 + 1)), next_cursor: "v1:12" });
    await vi.advanceTimersByTimeAsync(0);
    expect(timing.textContent).toContain("7 retained samples");
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples).toHaveBeenCalledTimes(3);
    expect(api.csvSamples).toHaveBeenCalledWith({
      after: "v1:0", source: reading.source, limit: 1000, window: { lastMs: 301000 },
    }, expect.any(AbortSignal));
    panel.dispose();
  });

  it("bounds reads to a snapshot and retains new arrivals for the next poll", async () => {
    const { panel, api, timing } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:2",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: [event(1, 0), event(2, 0.1), event(3, 0.2)], next_cursor: "v1:3",
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(timing.textContent).toContain("2 retained samples");
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:3",
    });
    api.csvSamples.mockResolvedValueOnce({ records: [event(3, 0.2)], next_cursor: "v1:3" });
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples.mock.lastCall?.[0].after).toBe("v1:2");
    expect(timing.textContent).toContain("3 retained samples");
    panel.dispose();
  });

  it("bounds empty advancing backlog work and resumes the cursor next poll", async () => {
    const { panel, api } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:40",
    });
    api.csvSamples.mockImplementation(async ({ after }) => ({
      records: [], next_cursor: `v1:${Number(after.slice(3)) + 1}`,
    }));
    await vi.advanceTimersByTimeAsync(0);
    expect(api.csvSamples).toHaveBeenCalledTimes(32);
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples).toHaveBeenCalledTimes(40);
    expect(api.csvSamples.mock.calls[32]?.[0].after).toBe("v1:32");
    panel.dispose();
  });

  it("reports unavailable legacy timing, preserves graph on journal errors, and resets on restart", async () => {
    const { panel, api, timing, state, context } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:2",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: [event(1, 0), { ...event(2, 1), data: {
        source: reading.source, event: "csv.sample",
        fields: { filename: "bench.csv", values: { input: "A1", raw: 999 }, device_time: "12:00:00" },
      } }], next_cursor: "v1:2",
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(timing.textContent).toContain("Timing unavailable for 1 samples");
    const draws = context.clearRect.mock.calls.length;
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:3",
    });
    api.csvSamples.mockRejectedValueOnce(new Error("journal down"));
    await vi.advanceTimersByTimeAsync(1000);
    expect(state.textContent).toContain("CSV data unavailable: journal down");
    expect(context.clearRect).toHaveBeenCalledTimes(draws);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-2", cursor: "v1:1",
    });
    api.csvSamples.mockResolvedValueOnce({ records: [event(1, 2)], next_cursor: "v1:1" });
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples.mock.lastCall?.[0].after).toBe("v1:0");
    expect(timing.textContent).toContain("1 retained samples");
    expect(timing.textContent).not.toContain("Timing unavailable");
    panel.dispose();
  });

  it("plots three raw input traces and means while retaining filename, receive time, and row count", async () => {
    const { panel, api, context, rows, state } = setup({
      ...populated, columns: ["rownum", "device_time", "input", "raw", "gain", "temperature"],
      latest: { ...reading, values: { input: "B2", raw: 4, gain: 32, temperature: 999999 } },
    });
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:4",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: CSV_INPUTS.map((input, index) =>
        event(index + 1, 1, { values: { input, raw: index + 1, temperature: 999999 } })),
      next_cursor: "v1:4",
    });
    await vi.advanceTimersByTimeAsync(0);
    const labels = context.fillText.mock.calls.map(([label]) => label);
    expect(labels).toEqual(expect.arrayContaining([
      ...CSV_INPUTS.flatMap((input) => [`${input} raw`, `${input} 1 s mean`]),
      "Estimated acquisition elapsed (s) · raw ADC counts",
    ]));
    expect(labels).not.toContain("temperature");
    expect(rows.children[0]!.children[1]!.children.map((row) => row.children[0]!.textContent))
      .toEqual(["A1", "A2", "B1"]);
    expect(state.textContent).toContain("bench.csv");
    expect(state.textContent).toContain("last received");
    expect(state.textContent).toContain("Rows received: 10");
    panel.dispose();
  });

  it.each([320, 850])("lays out each channel's legend without overlap at %i px", async (width) => {
    const { panel, api, context } = setup(populated, width);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:1",
    });
    api.csvSamples.mockResolvedValueOnce({ records: [event(1, 0)], next_cursor: "v1:1" });
    await vi.advanceTimersByTimeAsync(0);
    const names = CSV_INPUTS.flatMap((input) => [`${input} raw`, `${input} 1 s mean`]);
    const labels = context.fillText.mock.calls.filter(([text]) => names.includes(text)).slice(-names.length);
    expect(labels).toHaveLength(names.length);
    for (const [index, [text, x, y]] of labels.entries()) {
      const labelWidth = context.measureText(text).width;
      expect(x).toBeGreaterThanOrEqual(77);
      expect(x + labelWidth).toBeLessThanOrEqual(width - 10);
      const previous = labels[index - 1];
      if (index % 2 !== 0 && previous && previous[2] === y) {
        expect(x).toBeGreaterThanOrEqual(previous[1] + context.measureText(previous[0]).width + 18);
      }
    }
    panel.dispose();
  });

  it("connects each raw input across rows acquired for the other inputs", async () => {
    const { panel, api, context } = setup(populated);
    let segments = 0;
    const rawStrokes: number[] = [];
    context.beginPath.mockImplementation(() => { segments = 0; });
    context.lineTo.mockImplementation(() => { segments++; });
    context.stroke.mockImplementation(() => {
      if (context.lineWidth === 1 && ["#78b7ff", "#f0c36b", "#71ddb4", "#c792ea"].includes(context.strokeStyle)) {
        rawStrokes.push(segments);
      }
    });
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:8",
    });
    api.csvSamples.mockResolvedValueOnce({
      records: Array.from({ length: 8 }, (_, index) =>
        event(index + 1, index / 10, { values: { input: CSV_INPUTS[index % 4], raw: index } })),
      next_cursor: "v1:8",
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(rawStrokes.filter((segments) => segments > 0).slice(-4)).toEqual([1, 1, 1, 1]);
    panel.dispose();
  });

  it("omits missing sensors and all unrelated mapped fields from the latest table", async () => {
    const { panel, rows } = setup({
      ...populated, columns: ["device_time", "input", "raw", "gain"],
      latest: { ...reading, values: { input: "A1", raw: 3, gain: 64 } },
      recent: [
        { ...reading, filename: "old.csv", values: { input: "A2", raw: 99 } },
        { ...reading, values: { input: "B1", raw: "<img src=x>" } },
        { ...reading, values: { input: "temperature", raw: 1000 } },
      ],
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(rows.children[0]!.children[1]!.children.map((row) => row.children.map((cell) => cell.textContent)))
      .toEqual([["A1", "3"]]);
    panel.dispose();
  });

  it("deduplicates journal errors and resumes without dropping previously plotted batches", async () => {
    const { panel, api, timing, onError } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:2",
    });
    api.csvSamples
      .mockResolvedValueOnce({ records: [event(1, 0)], next_cursor: "v1:1" })
      .mockRejectedValue(new Error("journal down"));
    await vi.advanceTimersByTimeAsync(1000);
    expect(onError).toHaveBeenCalledTimes(1);
    expect(timing.textContent).toContain("1 retained samples");
    api.csvSamples.mockResolvedValueOnce({ records: [event(2, 0.5)], next_cursor: "v1:2" });
    await vi.advanceTimersByTimeAsync(1000);
    expect(api.csvSamples.mock.lastCall?.[0].after).toBe("v1:1");
    expect(timing.textContent).toContain("2 retained samples");
    panel.dispose();
  });

  it("does not loop on a stalled cursor and cancels pending journal reads on disposal", async () => {
    const { panel, api, state, timing } = setup(populated);
    api.serviceStatus.mockResolvedValue({
      service: "linkhub", api_version: 1, run_id: "run-1", cursor: "v1:1",
    });
    await vi.advanceTimersByTimeAsync(0);
    expect(api.csvSamples).toHaveBeenCalledTimes(1);
    expect(state.textContent).toContain("Journal cursor did not advance");
    let finish!: (batch: DiagnosticBatch) => void;
    api.csvSamples.mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
    await vi.advanceTimersByTimeAsync(1000);
    const signal = api.csvSamples.mock.lastCall?.[1];
    panel.dispose();
    expect(signal?.aborted).toBe(true);
    finish({ records: [event(1, 0)], next_cursor: "v1:1" });
    await vi.advanceTimersByTimeAsync(1000);
    expect(timing.textContent).not.toContain("1 retained samples");
    expect(api.csvSamples).toHaveBeenCalledTimes(2);
  });
});

function event(sequence: number, time: number, overrides: Record<string, unknown> = {}): DiagnosticRecord {
  return {
    cursor: `v1:${sequence}`, ingest_time_ns: time * 1e9, data: {
      source: reading.source, event: "csv.sample", fields: {
        filename: "bench.csv", sample_time_ns: time * 1e9, clock_epoch: 0,
        time_quality: "estimated", values: { input: "A1", raw: sequence, gain: 64 },
        ...overrides,
      },
    },
  };
}

function sample(time: number, raw: number | null, input: CsvInput = "A1"): CsvSample {
  return {
    sequence: 0n, filename: "bench.csv", epoch: 0, time, reset: false,
    A1: null, A2: null, B1: null, [input]: raw,
  };
}

describe("CSV one-second averaging", () => {
  it("averages only finite readings received in each experiment's first five seconds", () => {
    const calibration = new CsvCalibration(EXPERIMENT);
    const records = [
      event(1, 9.99, { values: { input: "A1", raw: -1000 } }),
      event(2, 10, { values: { input: "A1", raw: 100 } }),
      event(3, 11, { values: { input: "A1", raw: 104 } }),
      event(4, 14.999, { values: { input: "B1", raw: -300 } }),
      event(5, 15, { values: { input: "A1", raw: 9999 } }),
      event(6, 12, { values: { input: "A2", raw: NaN } }),
    ];
    calibration.append(records);
    expect(calibration.offsets).toEqual({ A1: 102, A2: null, B1: -300 });
    expect(calibration.counts).toEqual({ A1: 2, A2: 0, B1: 1 });
    expect(records[1]!.data.fields.values).toEqual({ input: "A1", raw: 100 });
    calibration.complete = true;
    calibration.append([event(7, 12, { values: { input: "A1", raw: 9999 } })]);
    expect(calibration.offsets.A1).toBe(102);
  });

  it("zeroes both raw traces and rolling means without mutating raw samples", () => {
    const samples = [sample(10, 100), sample(10.2, 200, "B1"), sample(10.9, 104), sample(11.5, 196, "B1")];
    const points = csvSeries(samples, { A1: 102, A2: null, B1: 198 })[0]!;
    expect(points.map((point) => point.A1)).toEqual([-2, null, 2, null]);
    expect(points.map((point) => point.means.A1)).toEqual([-2, -2, 0, 2]);
    expect(points.map((point) => point.B1)).toEqual([null, 2, null, -2]);
    expect(samples[0]!.A1).toBe(100);
    expect(csvSeries([sample(10, 123, "A2")], { A1: 102, A2: null, B1: 198 })[0]![0]!.A2).toBeNull();
  });

  it("demultiplexes labeled signed raw counts and drops the disconnected B2 input", () => {
    const model = new CsvModel();
    const raw = [-8388608, 0, 8388607];
    model.append([
      ...CSV_INPUTS.map((input, index) =>
        event(index + 1, index / 10, { values: { input, raw: raw[index], gain: index % 2 ? 32 : 64 } })),
      event(4, 0.3, { values: { input: "B2", raw: -42, gain: 32 } }),
    ]);
    expect(model.samples.map((sample) => CSV_INPUTS.map((input) => sample[input]))).toEqual([
      [-8388608, null, null], [null, 0, null], [null, null, 8388607],
    ]);
    expect(csvSeries(model.samples)[0]!.at(-1)!.means)
      .toEqual({ A1: -8388608, A2: 0, B1: 8388607 });
  });

  describe("CSV magnitude scaling", () => {
    it.each([[-0.0002, 0.0003], [-8_388_608, 8_388_607], [0, 0]])(
      "covers the observed extent [%s, %s] with a finite, nonzero axis", (min, max) => {
        const range = csvAxisRange([min, max]);
        expect(range.min).toBeLessThanOrEqual(min);
        expect(range.max).toBeGreaterThanOrEqual(max);
        expect(Number.isFinite(range.max - range.min)).toBe(true);
        expect(range.max).toBeGreaterThan(range.min);
      },
    );

    it("uses the nearest-rank 95th absolute percentile with symmetric limits, without mutating samples", () => {
      const values = [...Array<number>(38).fill(-2), 1e6, -1e6];
      const original = values.slice();
      const range = csvAxisRange(values);
      expect(range.min).toBe(-2);
      expect(range.max).toBe(2);
      expect(range.ticks.every((tick) => tick >= -2 && tick <= 2)).toBe(true);
      expect(values).toEqual(original);
      expect(csvAxisRange([0, 0, 0]).max).toBe(1);
      expect(csvAxisRange([1.23]).max).toBe(1.23);
      expect(csvAxisRange([-0.002, 0.003]).max).toBe(0.003);
    });
  });

  it("uses irregular acquisition spacing, inclusive window edges, and independent alternating inputs", () => {
    const points = csvSeries([
      sample(0, 2), sample(0.2, 12, "B1"), sample(0.2, 4),
      sample(1, 9), sample(1, 18, "B1"), sample(1.01, 11),
    ])[0]!;
    expect(points.map((point) => point.means.A1)).toEqual([2, 3, 3, 5, 5, 8]);
    expect(points.map((point) => point.means.B1)).toEqual([null, 12, 12, 15, 15, 15]);
    expect(points.map((point) => point.means.A2)).toEqual([null, null, null, null, null, null]);
  });

  it("sorts out-of-order rows in one epoch and includes equal timestamps", () => {
    const points = csvSeries([sample(0.5, 8), sample(0, 2), sample(0.5, 4)])[0]!;
    expect(points.map((point) => [point.time, point.means.A1])).toEqual([[0, 2], [0.5, 14 / 3], [0.5, 14 / 3]]);
  });

  it("neither connects nor averages across filenames, clock resets or unavailable timing", () => {
    const groups = csvSeries([
      sample(0, 100), { ...sample(0.1, 2), epoch: 1, reset: true },
      sample(0.2, 3), { ...sample(0.3, 4), filename: "other.csv" },
      { ...sample(0.4, 99), time: null }, { ...sample(0.5, 5), filename: "other.csv" },
    ]);
    expect(groups).toHaveLength(5);
    expect(groups.map((group) => group[0]!.means.A1)).toEqual([100, 2, 3, 4, 5]);
  });

  it("requires explicit valid acquisition metadata instead of receipt or raw device time", () => {
    expect(csvSample(event(1, 0, { sample_time_ns: null }))?.time).toBeNull();
    expect(csvSample(event(1, 0, { time_quality: "unavailable" }))?.time).toBeNull();
    expect(csvSample(event(1, 0, { clock_epoch: null }))?.time).toBeNull();
    expect(csvSample(event(1, 0, { values: { input: "A1", raw: NaN } })))
      .toMatchObject({ A1: null, A2: null, B1: null });
    expect(csvSample(event(1, 0, { values: { input: "A2", raw: "10" } }))?.A2).toBeNull();
    expect(csvSample(event(1, 0, { values: { input: "A", raw: 10 } }))).toBeNull();
  });

  it("retains at most 10,000 samples without relying on the five-row status preview", () => {
    const model = new CsvModel();
    model.append(Array.from({ length: 10_005 }, (_, i) => event(i + 1, i / 10)));
    expect(model.samples).toHaveLength(10_000);
    expect(model.samples[0]?.A1).toBe(6);
    model.clear();
    expect(model.samples).toEqual([]);
  });
});
