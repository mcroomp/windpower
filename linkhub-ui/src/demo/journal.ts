import type { MessageBatch, MessageRecord } from "../types";

export class DemoRequestError extends Error {
  constructor(message: string, readonly status = 400) {
    super(message);
  }
}

export function snapshotKey(record: MessageRecord): string | null {
  const keyedField = {
    NAMED_VALUE_FLOAT: "name", NAMED_VALUE_INT: "name", DEBUG_VECT: "name",
    DEBUG_FLOAT_ARRAY: "array_id", PID_TUNING: "axis", BATTERY_STATUS: "id",
  }[record.message];
  if (record.message === "STATUSTEXT") return null;
  return JSON.stringify([
    record.direction, record.system_id, record.component_id, record.message,
    keyedField ? record.fields[keyedField] : null,
  ]);
}

/** Finite browser-local journal reads shared by replay and interactive demos. */
export function readJournal(
  journal: readonly MessageRecord[],
  sequence: number,
  now: number,
  url: URL,
): MessageBatch {
  const match = /^v1:(\d+)$/.exec(url.searchParams.get("after") ?? "");
  if (!match) throw new DemoRequestError("Invalid journal cursor");
  const after = Number(match[1]);
  const names = url.searchParams.get("messages")?.split(",");
  const direction = url.searchParams.get("direction");
  const lag = url.searchParams.get("max_lag_ms");
  const cutoff = lag === null ? -Infinity : now * 1000 - Number(lag);
  const start = Math.max(0, after - (sequence - journal.length));
  let records = journal.slice(start).filter((record) =>
    (!direction || record.direction === direction)
    && (!names || names.includes(record.message))
    && record.received_time_ns / 1e6 >= cutoff);
  if (url.searchParams.get("collapse") === "true") {
    const latest = new Map<string, MessageRecord>();
    for (const record of records) {
      const key = snapshotKey(record);
      if (key !== null) latest.set(key, record);
    }
    records = records.filter((record) => {
      const key = snapshotKey(record);
      return key === null || latest.get(key) === record;
    });
  }
  const limit = Number(url.searchParams.get("limit") ?? 1000);
  if (!Number.isInteger(limit) || limit < 1) throw new DemoRequestError("Journal limit must be a positive integer");
  const limited = records.length > limit;
  records = records.slice(0, limit);
  return { records, next_cursor: limited ? records.at(-1)!.cursor : `v1:${sequence}` };
}
