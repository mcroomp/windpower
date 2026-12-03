import type { DiagnosticRecord, ExperimentInfo } from "./types";

// B2 has no strain gauge connected; its rows are ignored.
export const CSV_INPUTS = ["A1", "A2", "B1"] as const;
export type CsvInput = typeof CSV_INPUTS[number];
type CsvValues = Record<CsvInput, number | null>;
export const CSV_ZERO_SECONDS = 5;
export type CsvExperiment = Pick<ExperimentInfo, "id" | "run_id" | "started_at_ns" | "start_cursor" | "elapsed_ns">;

export function cursorSequence(cursor: string): bigint {
  if (!/^v1:\d+$/.test(cursor)) throw new Error(`Invalid journal cursor: ${cursor}`);
  return BigInt(cursor.slice(3));
}

export class CsvCalibration {
  readonly offsets = csvValues(null);
  readonly counts = { A1: 0, A2: 0, B1: 0 };
  complete = false;
  readonly startSequence: bigint;

  constructor(readonly experiment: CsvExperiment) {
    this.startSequence = cursorSequence(experiment.start_cursor);
  }

  append(records: readonly DiagnosticRecord[]): void {
    if (this.complete) return;
    const start = this.experiment.started_at_ns / 1e9;
    for (const record of records) {
      if (cursorSequence(record.cursor) <= this.startSequence) continue;
      const received = record.ingest_time_ns === undefined ? null : numeric(record.ingest_time_ns);
      if (received === null || received / 1e9 < start || received / 1e9 >= start + CSV_ZERO_SECONDS) continue;
      const values = csvValues(record.data.fields.values);
      for (const input of CSV_INPUTS) {
        const value = values[input];
        if (value === null) continue;
        const count = ++this.counts[input];
        const mean = this.offsets[input];
        this.offsets[input] = mean === null ? value : mean + (value - mean) / count;
      }
    }
  }
}

export interface CsvZero {
  offsets: CsvValues;
  counts: Record<CsvInput, number>;
}

/** Per-input means of retained samples LinkHub received in the five seconds ending at the newest receipt. */
export function csvRecentZero(samples: readonly CsvSample[]): CsvZero | null {
  const received = samples.flatMap((sample) => sample.receivedTime === undefined ? [] : [sample.receivedTime]);
  if (!received.length) return null;
  const end = Math.max(...received);
  const zero: CsvZero = { offsets: csvValues(null), counts: { A1: 0, A2: 0, B1: 0 } };
  for (const sample of samples) {
    if (sample.receivedTime === undefined || sample.receivedTime < end - CSV_ZERO_SECONDS) continue;
    for (const input of CSV_INPUTS) {
      const value = sample[input];
      if (value === null) continue;
      const count = ++zero.counts[input];
      const mean = zero.offsets[input];
      zero.offsets[input] = mean === null ? value : mean + (value - mean) / count;
    }
  }
  return zero;
}

export interface CsvSample extends CsvValues {
  sequence: bigint;
  filename: string;
  epoch: number | null;
  time: number | null;
  receivedTime?: number;
  reset: boolean;
}

export interface CsvPoint extends CsvValues {
  time: number;
  means: CsvValues;
}

const numeric = (value: unknown): number | null =>
  typeof value === "number" && Number.isFinite(value) ? value : null;

export function csvValues(values: unknown): CsvValues {
  const result: CsvValues = { A1: null, A2: null, B1: null };
  if (typeof values !== "object" || values === null || !("input" in values) || !("raw" in values)) {
    return result;
  }
  const input = CSV_INPUTS.find((input) => input === values.input);
  if (input) result[input] = numeric(values.raw);
  return result;
}

export function csvSample(record: DiagnosticRecord): CsvSample | null {
  const fields = record.data.fields;
  if (typeof fields.filename !== "string" || typeof fields.values !== "object"
    || fields.values === null || Array.isArray(fields.values)) return null;
  const label = (fields.values as { input?: unknown }).input;
  if (!CSV_INPUTS.some((input) => input === label)) return null;
  const quality = fields.time_quality;
  const timed = quality === "estimated" || quality === "clock_reset" || quality === "out_of_order";
  const ns = timed ? numeric(fields.sample_time_ns) : null;
  const epoch = timed ? numeric(fields.clock_epoch) : null;
  return {
    sequence: cursorSequence(record.cursor),
    filename: fields.filename, epoch, time: ns === null || epoch === null ? null : ns / 1e9,
    receivedTime: record.ingest_time_ns === undefined ? undefined : record.ingest_time_ns / 1e9,
    reset: quality === "clock_reset",
    ...csvValues(fields.values),
  };
}

/** Inclusive [t - 1, t] arithmetic means, independently for each finite field. */
export function csvSeries(samples: readonly CsvSample[], offsets?: CsvValues): CsvPoint[][] {
  if (offsets) {
    samples = samples.map((sample) => {
      const values = csvValues(null);
      for (const input of CSV_INPUTS) {
        const value = sample[input];
        const offset = offsets[input];
        if (value !== null && offset !== null) values[input] = value - offset;
      }
      return { ...sample, ...values };
    });
  }
  const groups: CsvSample[][] = [];
  let previous: CsvSample | undefined;
  for (const sample of samples) {
    if (sample.time === null) {
      previous = undefined;
      continue;
    }
    if (!previous || sample.reset || previous.filename !== sample.filename || previous.epoch !== sample.epoch) {
      groups.push([]);
    }
    groups.at(-1)!.push(sample);
    previous = sample;
  }
  return groups.map((group) => {
    const sorted = group.slice().sort((a, b) => a.time! - b.time!);
    const points: CsvPoint[] = [];
    let start = 0;
    let end = 0;
    const sums = { A1: 0, A2: 0, B1: 0 };
    const counts = { A1: 0, A2: 0, B1: 0 };
    for (const sample of sorted) {
      const time = sample.time!;
      // Include simultaneous acquisitions regardless of their journal arrival order.
      while (end < sorted.length && sorted[end]!.time! <= time) {
        const added = sorted[end++]!;
        for (const input of CSV_INPUTS) {
          if (added[input] !== null) { sums[input] += added[input]; counts[input]++; }
        }
      }
      while (sorted[start]!.time! < time - 1) {
        const removed = sorted[start++]!;
        for (const input of CSV_INPUTS) {
          if (removed[input] !== null) { sums[input] -= removed[input]; counts[input]--; }
        }
      }
      const means = csvValues(null);
      for (const input of CSV_INPUTS) {
        means[input] = counts[input] ? sums[input] / counts[input] : null;
      }
      points.push({
        time, A1: sample.A1, A2: sample.A2, B1: sample.B1, means,
      });
    }
    return points;
  });
}

export class CsvModel {
  readonly samples: CsvSample[] = [];

  append(records: readonly DiagnosticRecord[], cutoff = -Infinity): void {
    for (const record of records) {
      const sample = csvSample(record);
      if (sample) this.samples.push(sample);
    }
    this.prune(cutoff);
    if (this.samples.length > 10_000) this.samples.splice(0, this.samples.length - 10_000);
  }

  prune(cutoff: number): boolean {
    const length = this.samples.length;
    let kept = 0;
    for (const sample of this.samples) {
      if ((sample.time ?? sample.receivedTime ?? -Infinity) >= cutoff - 1) this.samples[kept++] = sample;
    }
    this.samples.length = kept;
    return kept !== length;
  }

  clear(): void { this.samples.length = 0; }
}
