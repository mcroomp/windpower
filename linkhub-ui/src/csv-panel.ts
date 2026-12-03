import type { LinkHubApi } from "./api";
import type { CsvStatus, ExperimentInfo } from "./types";
import {
  CSV_INPUTS, CSV_ZERO_SECONDS, CsvCalibration, CsvModel, csvRecentZero, csvSeries, csvValues, cursorSequence,
  type CsvZero,
} from "./csv-model";
import { drawCsvChart } from "./csv-chart";

const WINDOW_SECONDS = 5 * 60;

export class CsvPanel {
  private readonly controller = new AbortController();
  private readonly state: HTMLElement;
  private readonly summary: HTMLElement;
  private readonly rows: HTMLElement;
  private readonly canvases: HTMLCanvasElement[];
  private readonly zeroState: HTMLElement;
  private readonly zeroButton: HTMLButtonElement;
  private readonly clearZeroButton: HTMLButtonElement;
  private readonly timing: HTMLElement;
  private readonly observer: ResizeObserver;
  private readonly model = new CsvModel();
  private cursor = "v1:0";
  private runId: string | undefined;
  private source: string | undefined;
  private totalRows = 0;
  private timer: ReturnType<typeof setTimeout> | undefined;
  private disposed = false;
  private lastError: string | null = null;
  private calibration: CsvCalibration | null = null;
  private calibrationCursor = "v1:0";
  private manualZero: CsvZero | null = null;
  private status: CsvStatus | null = null;
  private experimentElapsed = 0;
  private serverTime: { seconds: number; at: number } | null = null;

  constructor(
    private readonly root: HTMLElement,
    private readonly api: Pick<LinkHubApi, "csvStatus" | "csvSamples" | "serviceStatus" | "experiment">,
    private readonly onError: (message: string) => void,
  ) {
    root.innerHTML = `
      <div class="csv-head" data-panel-summary><span data-csv="summary" role="status">Waiting for CSV samples</span>
        <button type="button" data-csv="zero-button" title="Average each input over the last 5 seconds received and display readings relative to it">Zero gauges</button>
        <button type="button" data-csv="clear-zero" hidden>Clear zero</button>
      </div>
      <div data-csv="state" role="status"></div>
      <div data-csv="zero" role="status"></div>
      ${CSV_INPUTS.map((input) => `<canvas class="csv-chart" data-csv="chart-${input}" aria-label="${input} ADC counts and trailing one-second average, symmetric 95th-percentile magnitude scale"></canvas>`).join("\n")}
      <div data-csv="timing" role="status"></div>
      <div class="csv-rows" data-csv="rows"></div>
    `;
    this.state = this.element('[data-csv="state"]');
    this.summary = this.element('[data-csv="summary"]');
    this.rows = this.element('[data-csv="rows"]');
    this.zeroState = this.element('[data-csv="zero"]');
    this.zeroButton = this.element('[data-csv="zero-button"]') as HTMLButtonElement;
    this.clearZeroButton = this.element('[data-csv="clear-zero"]') as HTMLButtonElement;
    this.zeroButton.addEventListener("click", this.zero);
    this.clearZeroButton.addEventListener("click", this.clearZero);
    this.canvases = CSV_INPUTS.map((input) => {
      const canvas = root.querySelector<HTMLCanvasElement>(`[data-csv="chart-${input}"]`);
      if (!canvas) throw new Error(`Missing CSV chart for ${input}`);
      return canvas;
    });
    this.timing = this.element('[data-csv="timing"]');
    this.observer = new ResizeObserver(() => this.draw());
    for (const canvas of this.canvases) this.observer.observe(canvas);
    void this.refresh();
  }

  dispose(): void {
    this.disposed = true;
    clearTimeout(this.timer);
    this.controller.abort();
    this.observer.disconnect();
    this.zeroButton.removeEventListener("click", this.zero);
    this.clearZeroButton.removeEventListener("click", this.clearZero);
  }

  private readonly zero = (): void => {
    if (this.calibration) return;
    const zero = csvRecentZero(this.model.samples);
    if (!zero) {
      this.onError("Cannot zero strain gauges: no CSV samples have been received");
      return;
    }
    this.manualZero = zero;
    if (this.status) this.render(this.status);
    this.draw();
  };

  private readonly clearZero = (): void => {
    this.manualZero = null;
    if (this.status) this.render(this.status);
    this.draw();
  };

  private async refresh(): Promise<void> {
    try {
      if (this.model.samples.some((sample) => (sample.time ?? sample.receivedTime ?? -Infinity) < this.cutoff())) {
        this.draw();
      }
      const status = await this.api.csvStatus(this.controller.signal);
      if (this.disposed) return;
      if (status.available && status.latest) {
        const previousCalibration = this.calibration;
        const active = await this.api.experiment();
        if (this.disposed) return;
        const service = await this.api.serviceStatus(
          AbortSignal.any([this.controller.signal, AbortSignal.timeout(3_000)]),
        );
        if (this.disposed) return;
        const tail = cursorSequence(service.cursor);
        if (this.runId !== service.run_id || this.source !== status.latest.source
          || status.rows_received < this.totalRows || cursorSequence(this.cursor) > tail) {
          this.model.clear();
          this.calibration = null;
          this.manualZero = null;
          this.serverTime = null;
          this.cursor = "v1:0";
        }
        this.runId = service.run_id;
        this.source = status.latest.source;
        this.totalRows = status.rows_received;
        if (active && active.run_id !== service.run_id) throw new Error("Experiment and CSV service runs differ; retrying");
        this.setExperiment(active);
        this.render(status);
        let calibrationPages = 0;
        if (this.calibration) {
          calibrationPages = await this.readCalibration(service.cursor);
          if (this.disposed) return;
          this.render(status);
          this.draw();
        } else if (previousCalibration) {
          this.draw();
        }
        // Bound each poll to a fixed journal snapshot and a finite number of pages.
        for (let page = calibrationPages; page < 32 && cursorSequence(this.cursor) < tail; page++) {
          const batch = await this.api.csvSamples({
            after: this.cursor, source: this.source, limit: 1_000, window: { lastMs: 301_000 },
          }, this.controller.signal);
          if (this.disposed) return;
          const next = cursorSequence(batch.next_cursor);
          if (next <= cursorSequence(this.cursor)) throw new Error("Journal cursor did not advance");
          this.model.append(batch.records.filter((record) => cursorSequence(record.cursor) <= tail), this.cutoff());
          this.cursor = next > tail ? service.cursor : batch.next_cursor;
          this.draw();
        }
      } else {
        this.render(status);
      }
      this.lastError = null;
    } catch (error) {
      if (this.disposed) return;
      const message = `CSV data unavailable: ${error instanceof Error ? error.message : String(error)}`;
      this.state.textContent = message;
      this.state.classList.toggle("error", true);
      this.summary.textContent = message;
      this.summary.title = message;
      this.summary.classList.toggle("error", true);
      if (message !== this.lastError) this.onError(message);
      this.lastError = message;
    } finally {
      if (!this.disposed) this.timer = setTimeout(() => void this.refresh(), 1_000);
    }
  }

  private setExperiment(active: ExperimentInfo | null): void {
    if (!active) {
      this.calibration = null;
      return;
    }
    this.manualZero = null;
    if (!Number.isFinite(active.started_at_ns) || !Number.isFinite(active.elapsed_ns)) {
      throw new Error("Experiment timing is missing; rebuild and restart LinkHub");
    }
    this.experimentElapsed = active.elapsed_ns / 1e9;
    this.serverTime = { seconds: active.started_at_ns / 1e9 + this.experimentElapsed, at: performance.now() };
    if (active.id !== this.calibration?.experiment.id) {
      this.calibration = new CsvCalibration(active);
      this.calibrationCursor = active.start_cursor;
    }
  }

  private async readCalibration(tailCursor: string): Promise<number> {
    const calibration = this.calibration;
    if (!calibration || calibration.complete || !this.source) return 0;
    const tail = cursorSequence(tailCursor);
    let pages = 0;
    while (pages < 32 && cursorSequence(this.calibrationCursor) < tail) {
      const batch = await this.api.csvSamples({
        after: this.calibrationCursor, source: this.source, limit: 1_000,
        window: {
          sinceNs: calibration.experiment.started_at_ns,
          untilNs: calibration.experiment.started_at_ns + CSV_ZERO_SECONDS * 1e9,
        },
      }, this.controller.signal);
      pages++;
      if (this.disposed) return pages;
      const next = cursorSequence(batch.next_cursor);
      if (next <= cursorSequence(this.calibrationCursor)) throw new Error("Calibration journal cursor did not advance");
      calibration.append(batch.records.filter((record) => cursorSequence(record.cursor) <= tail));
      this.calibrationCursor = next > tail ? tailCursor : batch.next_cursor;
    }
    calibration.complete = this.experimentElapsed >= CSV_ZERO_SECONDS && cursorSequence(this.calibrationCursor) >= tail;
    return pages;
  }

  private render(status: CsvStatus): void {
    this.status = status;
    if (!status.available || !status.latest) {
      this.state.textContent = status.available ? "Waiting for CSV samples" : "CSV input unavailable";
      this.summary.textContent = this.state.textContent;
      this.summary.title = this.state.textContent;
      this.state.classList.toggle("error", false);
      this.summary.classList.toggle("error", false);
      this.rows.replaceChildren();
      this.model.clear();
      this.calibration = null;
      this.manualZero = null;
      this.cursor = "v1:0";
      this.source = undefined;
      this.draw();
      return;
    }
    const time = (ns: number) => new Date(ns / 1e6).toLocaleTimeString();
    this.state.classList.toggle("error", false);
    this.state.textContent = `${status.latest.source} | ${status.latest.filename} | Rows received: ${status.rows_received} | last received ${time(status.latest.received_time_ns)}`;
    const table = document.createElement("table");
    const head = document.createElement("thead");
    const heading = document.createElement("tr");
    const zeroed = this.calibration ?? this.manualZero;
    for (const name of zeroed ? ["Field", "Latest raw counts", "Zeroed counts"] : ["Field", "Latest value"]) {
      const cell = document.createElement("th");
      cell.textContent = name;
      heading.append(cell);
    }
    head.append(heading);
    const body = document.createElement("tbody");
    const latest = csvValues(null);
    for (const reading of [...status.recent, status.latest]) {
      if (reading.source !== status.latest.source || reading.filename !== status.latest.filename) continue;
      const values = csvValues(reading.values);
      for (const input of CSV_INPUTS) {
        if (values[input] !== null) latest[input] = values[input];
      }
    }
    const fields = CSV_INPUTS.filter((field) => latest[field] !== null);
    this.summary.classList.toggle("error", false);
    this.summary.textContent = `${fields.map((field) => {
      const offset = zeroed?.offsets[field];
      const value = this.calibration && !this.calibration.complete ? "calibrating"
        : zeroed && (offset === null || offset === undefined) ? "no baseline"
        : String(latest[field]! - (offset ?? 0));
      return `${field} ${value}`;
    }).join(" / ") || "No gauge readings"} | ${status.rows_received} rows`;
    this.summary.title = this.state.textContent;
    for (const field of fields) {
      const tr = document.createElement("tr");
      const cells = [field, String(latest[field])];
      if (this.calibration) {
        const offset = this.calibration.offsets[field];
        cells.push(!this.calibration.complete ? "Calibrating"
          : offset === null ? "No baseline samples" : String(latest[field]! - offset));
      } else if (this.manualZero) {
        const offset = this.manualZero.offsets[field];
        cells.push(offset === null ? "No baseline samples" : String(latest[field]! - offset));
      }
      for (const value of cells) {
        const cell = document.createElement("td");
        cell.textContent = value;
        tr.append(cell);
      }
      body.append(tr);
    }
    table.append(head, body);
    this.rows.replaceChildren(table);
  }

  private draw(): void {
    if (this.disposed) return;
    const cutoff = this.cutoff();
    this.model.prune(cutoff);
    const calibration = this.calibration;
    const samples = calibration
      ? this.model.samples.filter((sample) => sample.sequence > calibration.startSequence)
      : this.model.samples;
    const visible = samples.filter((sample) => (sample.time ?? sample.receivedTime ?? -Infinity) >= cutoff);
    const unavailable = visible.filter((sample) => sample.time === null).length;
    this.timing.textContent = !visible.length
      ? "No CSV samples in the last 5 minutes"
      : `${visible.length} retained samples in the last 5 minutes | Estimated acquisition timing; separate curves per file/clock epoch`
        + (unavailable ? ` | Timing unavailable for ${unavailable} samples (not plotted or averaged)` : "");
    const manual = calibration ? null : this.manualZero;
    this.zeroButton.hidden = calibration !== null;
    this.zeroButton.disabled = !this.model.samples.some((sample) => sample.receivedTime !== undefined);
    this.clearZeroButton.hidden = manual === null;
    this.zeroState.textContent = manual
      ? `Manually zeroed from the last 5 seconds received | ${CSV_INPUTS.map((input) =>
        `${input}: ${manual.counts[input] ? `${manual.counts[input]} samples` : "no baseline samples"}`).join(" | ")}`
      : !calibration
      ? "Raw ADC counts | Press Zero gauges to zero each input from the last 5 seconds, or start an experiment to zero from its first 5 seconds"
      : !calibration.complete
        ? this.experimentElapsed < CSV_ZERO_SECONDS
          ? `Zero calibration: ${Math.ceil(CSV_ZERO_SECONDS - this.experimentElapsed)} seconds remaining; keep gauges unloaded`
          : "Loading first-five-second zero calibration"
        : `Zero calibrated from the first 5 seconds | ${CSV_INPUTS.map((input) =>
          `${input}: ${calibration.counts[input] ? `${calibration.counts[input]} samples` : "no baseline samples"}`).join(" | ")}`;
    const offsets = calibration ? calibration.complete ? calibration.offsets : csvValues(null) : manual?.offsets;
    const groups = csvSeries(samples, offsets).map((group) => group.filter((point) => point.time >= cutoff));
    for (const [index, input] of CSV_INPUTS.entries()) {
      const empty = calibration && !calibration.complete ? `${input}: calibrating zero`
        : calibration && calibration.offsets[input] === null ? `${input}: no baseline samples in the first 5 seconds`
          : manual && manual.offsets[input] === null ? `${input}: no baseline samples in the 5 seconds before zeroing`
            : `${input}: no timed samples to plot`;
      drawCsvChart(this.canvases[index]!, groups, input, offsets !== undefined, empty);
    }
  }

  private cutoff(): number {
    const now = this.serverTime
      ? this.serverTime.seconds + (performance.now() - this.serverTime.at) / 1_000 : Date.now() / 1_000;
    return now - WINDOW_SECONDS;
  }

  private element(selector: string): HTMLElement {
    const element = this.root.querySelector<HTMLElement>(selector);
    if (!element) throw new Error(`Missing CSV panel element ${selector}`);
    return element;
  }
}
