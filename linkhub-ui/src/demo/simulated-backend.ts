import qrcode from "qrcode-generator";
import recording from "./pumping-cycle.json";
import { DemoRequestError, readJournal } from "./journal";
import { DemoSimulator } from "./simulator";
import {
  MavCmd, MavParamType, MavResult,
} from "../generated/protocol";
import { enumName, heartbeatState, mavEnum } from "../mav";
import { sleep } from "../sleep";
import { TELEMETRY_PROFILES } from "../telemetry-rates";
import type {
  ExperimentFinalization, ExperimentInfo, JsonObject, LinkHubStatus, MessageRecord, ParameterResult, SavedExperiment,
} from "../types";

const GENERATION = "browser-simulator:1";
const MAX_RECORDS = 60_000;
const SAMPLE_HZ = 100;
const cameraQr = qrcode(0, "L");
cameraQr.addData("RAWES DEMO: CAMERA PAIRING EXAMPLE ONLY. NO CONNECTION.", "Alphanumeric");
cameraQr.make();
const CAMERA_QR_SVG = cameraQr.createSvgTag({ cellSize: 4, margin: 16, scalable: true });
const INPUT_LIMITS: Record<string, readonly [number, number]> = {
  RAWES_THR: [0, 1], RAWES_COL: [0, 1], RAWES_RLL: [-1, 1], RAWES_PIT: [-1, 1],
  RAWES_ROFF: [-Math.PI / 6, Math.PI / 6], RAWES_POFF: [-Math.PI / 6, Math.PI / 6],
  RAWES_YOFF: [-Math.PI, Math.PI],
};

function object(value: unknown): JsonObject {
  if (!value || typeof value !== "object" || Array.isArray(value)) throw new DemoRequestError("Expected a JSON object");
  return value as JsonObject;
}

function finite(value: unknown, name: string, min = -Infinity, max = Infinity): number {
  if (typeof value !== "number" || !Number.isFinite(value) || value < min || value > max) {
    throw new DemoRequestError(`${name} must be a finite number within ${min}..${max}`);
  }
  return value;
}

function text(value: unknown, name: string): string {
  if (typeof value !== "string" || !value.trim()) throw new DemoRequestError(`${name} is required`);
  return value.trim();
}

/** Replaces the service only in the static demo build; never performs network I/O. */
export class SimulatedBackend {
  private readonly parameters = new Map<string, ParameterResult>();
  private readonly model: DemoSimulator;
  private readonly rates = new Map<string, number | null>(Object.entries(TELEMETRY_PROFILES.wifi.rates));
  private readonly delivered = new Map<string, number>();
  private readonly journal: MessageRecord[] = [];
  private readonly started: number;
  private readonly epoch = Date.now() / 1000;
  private sequence = 0;
  private received = 0;
  private transmitted = 0;
  private simulatedTime = 0;
  private active: ExperimentInfo | null = null;
  private experimentNumber = 0;
  private readonly finalizations = new Map<string, ExperimentFinalization>();
  private readonly savedExperiments = new Map<string, SavedExperiment>();

  constructor(private readonly clock: () => number = () => performance.now()) {
    this.started = clock();
    const types: Record<string, { type: string }> = recording.parameterTypes;
    for (const [name, value] of Object.entries(recording.parameters)) {
      this.parameters.set(name, { name, value, type: types[name] ?? mavEnum(Number.isInteger(value) ? MavParamType.INT32 : MavParamType.REAL32) });
    }
    // Recorded parameter values seed the fake bench, not its armed/flight state.
    for (const [name, value] of Object.entries({
      RAWES_MODE: 0, H_FLYBAR_MODE: 1, H_SV_MAN: 0, H_YAW_TRIM: 0,
      IM_ACRO_COL_EXP: 0, H_RSC_RUNUP_TIME: 2, H_RSC_RAMP_TIME: 1, RAWES_TEL_HZ: 20,
    })) {
      const parameter = this.parameters.get(name);
      if (!parameter) throw new Error(`Recording lacks simulator seed ${name}`);
      this.parameters.set(name, { ...parameter, value });
    }
    this.model = new DemoSimulator(this.parameters);
    this.publish(0, true);
    this.append("STATUSTEXT", this.model.text("BROWSER SIMULATOR: synthetic bench; no hardware or data saving."), 0);
  }

  private now(): number {
    return Math.max(0, (this.clock() - this.started) / 1000);
  }

  private get cursor(): string { return `v1:${this.sequence}`; }

  private append(message: string, fields: JsonObject, time: number, direction: "rx" | "tx" = "rx"): void {
    this.sequence += 1;
    if (direction === "rx") this.received += 1;
    else this.transmitted += 1;
    this.journal.push({
      message, fields, direction, system_id: direction === "rx" ? 1 : 255, component_id: 1,
      cursor: this.cursor, received_time: new Date((this.epoch + time) * 1000).toISOString(),
      received_time_ns: Math.round((this.epoch + time) * 1e9),
      sim_clock: { epoch: 1, time_boot_ms: Math.round(time * 1000), quality: "browser-simulation" },
    });
  }

  private publish(time: number, force = false): void {
    for (const [message, fields] of Object.entries(this.model.messages(time))) {
      const rate = message === "DEBUG_FLOAT_ARRAY" ? this.model.parameter("RAWES_TEL_HZ")
        : this.rates.get(message) ?? (message === "HEARTBEAT" || message === "EXTENDED_SYS_STATE" ? 2 : 10);
      if (!force && (rate === 0 || time - (this.delivered.get(message) ?? -Infinity) < 1 / Math.min(rate, SAMPLE_HZ) - 1e-6)) continue;
      this.delivered.set(message, time);
      this.append(message, fields, time);
    }
  }

  private advance(): void {
    const now = this.now();
    // Do not generate an unbounded telemetry backlog when a tab resumes.
    this.simulatedTime = Math.max(this.simulatedTime, now - 10);
    while (this.simulatedTime + 1 / SAMPLE_HZ <= now + 1e-9) {
      this.simulatedTime += 1 / SAMPLE_HZ;
      const events = this.model.step(1 / SAMPLE_HZ, this.simulatedTime);
      if (this.simulatedTime >= now - 1) {
        for (const event of events) this.append("STATUSTEXT", this.model.text(event), this.simulatedTime);
        this.publish(this.simulatedTime);
      }
    }
    if (this.active) {
      this.active.elapsed_ns = Math.max(0, Math.round((this.epoch + now) * 1e9) - this.active.started_at_ns);
      if (this.active.snapshot.state === "capturing" && this.active.elapsed_ns >= 750_000_000) {
        this.active.snapshot = {
          state: "complete", error: null, parameter_count: this.parameters.size,
          scripts: [], completed_at_ns: Math.round((this.epoch + now) * 1e9),
        };
      }
    }
    if (this.journal.length > MAX_RECORDS) this.journal.splice(0, this.journal.length - MAX_RECORDS);
  }

  private status(): LinkHubStatus {
    const state = heartbeatState(this.model.messages(this.now()).HEARTBEAT!);
    if (!state) throw new Error("Invalid simulator heartbeat");
    const rx: Record<string, number> = {};
    const tx: Record<string, number> = {};
    const cutoff = this.epoch + this.now() - 3;
    for (let index = this.journal.length - 1; index >= 0; index -= 1) {
      const record = this.journal[index]!;
      if (record.received_time_ns / 1e9 < cutoff) break;
      const rates = record.direction === "rx" ? rx : tx;
      rates[record.message] = (rates[record.message] ?? 0) + 64 / 3;
    }
    return {
      ...state, connected: true, ready: true, connection: "browser-simulator",
      port: null, baud: null, native_usb: false, clock_epoch: 1, target_system: 1, target_component: 1,
      latest_time_boot_ms: Math.round(this.now() * 1000), generation: GENERATION, cursor: this.cursor,
      received_messages: this.received, transmitted_messages: this.transmitted,
      received_bytes: this.received * 64, transmitted_bytes: this.transmitted * 64,
      rx_bps: Object.values(rx).reduce((sum, value) => sum + value, 0),
      tx_bps: Object.values(tx).reduce((sum, value) => sum + value, 0),
      rx_bps_by_message: rx, tx_bps_by_message: tx,
    };
  }

  private requireExperiment(): ExperimentInfo {
    if (!this.active) throw new DemoRequestError("Start an experiment first", 409);
    return this.active;
  }

  private requireChecks(): void {
    const active = this.requireExperiment();
    if (active.stopping) throw new DemoRequestError("Experiment is stopping; motor starts and renewals are locked", 409);
    if (active.snapshot.state !== "complete") {
      throw new DemoRequestError("Simulated snapshot is still being captured", 409);
    }
  }

  private getParameter(name: string): ParameterResult {
    const parameter = this.parameters.get(name);
    if (!parameter) throw new DemoRequestError(`Unknown simulator parameter: ${name}`, 404);
    return parameter;
  }

  private parameterWrite(name: string, body: JsonObject): ParameterResult {
    const parameter = this.getParameter(name);
    const value = finite(body.value, name);
    const type = Object.values(MavParamType).find((candidate) => candidate === enumName(body.type));
    if (type === undefined) throw new DemoRequestError("Invalid parameter type");
    if (type !== MavParamType.REAL32 && !Number.isInteger(value)) throw new DemoRequestError(`${name} requires an integer`);
    if (name === "RAWES_MODE" && ![0, 2, 3, 6].includes(value)) throw new DemoRequestError("Simulator supports RAWES_MODE 0, 2, 3 and 6 only");
    if (name === "RAWES_TEL_HZ") finite(value, name, 0, 300);
    if (/^ATC_(RAT_|ANG_|ACC_|RATE_|INPUT_TC)/.test(name) && value < 0) throw new DemoRequestError("Control gains and limits must be nonnegative");
    if (name === "RAWES_YFF_TAU" || name === "RAWES_YAW_SLP") finite(value, name, 0);
    if (name === "RAWES_YFF_MAX" || name === "H_YAW_TRIM") finite(value, name, 0, 1);
    if (name === "H_CYC_MAX") finite(value, name, 0, 4500);
    if (name === "SERVO9_FUNCTION" && value !== 36) throw new DemoRequestError("SERVO9_FUNCTION must remain 36");
    if (name === "H_SW_TYPE" && value !== 3) throw new DemoRequestError("Simulator supports H3-120 swash only");
    return { ...parameter, value, type: mavEnum(type) };
  }

  private publishParameter(parameter: ParameterResult): void {
    this.append("PARAM_VALUE", {
      param_id: parameter.name, param_value: parameter.value, param_type: parameter.type,
      param_count: this.parameters.size, param_index: 65535,
    }, this.now());
  }

  private command(body: JsonObject): JsonObject {
    const command = enumName(body.command);
    if (!Array.isArray(body.params)) throw new DemoRequestError("Command params must be an array");
    const params = body.params.map((value) => finite(value, "Command parameter"));
    let result = MavResult.ACCEPTED;
    switch (command) {
      case MavCmd.COMPONENT_ARM_DISARM:
        if (params[0] !== 0 && params[0] !== 1) throw new DemoRequestError("Arm state must be 0 or 1");
        if (params[0] === 1) this.requireChecks();
        this.model.arm(params[0] === 1, this.now());
        break;
      case MavCmd.DO_SET_MODE:
        if (![1, 4, 20].includes(params[1] ?? -1)) throw new DemoRequestError("Simulator supports ACRO, GUIDED and GUIDED_NOGPS");
        this.model.mode = params[1]!;
        break;
      case MavCmd.USER_1:
        if (!this.model.armed || this.model.parameter("RAWES_MODE") !== 2
          || !Number.isFinite(this.model.input("RAWES_THR", NaN))) result = MavResult.DENIED;
        else { this.model.capture(); this.model.mode = 20; }
        break;
      case MavCmd.USER_2:
        if (!this.model.armed || this.model.mode !== 20 || this.model.parameter("RAWES_MODE") !== 3) result = MavResult.DENIED;
        else this.model.enterPassive(params[0] ?? 0);
        break;
      default: result = MavResult.UNSUPPORTED;
    }
    if (!command) throw new DemoRequestError("Command must be a MAVLink enum");
    this.append("COMMAND_LONG", {
      command: body.command, ...Object.fromEntries(params.map((value, index) => [`param${index + 1}`, value])),
    }, this.now(), "tx");
    this.append("COMMAND_ACK", { command: body.command, result: mavEnum(result) }, this.now());
    this.model.step(0, this.now());
    this.publish(this.now(), true);
    return { command: body.command, result: mavEnum(result), after_cursor: this.cursor };
  }

  readonly fetch: typeof fetch = async (input, init) => {
    const signal = init?.signal ?? (input instanceof Request ? input.signal : undefined);
    signal?.throwIfAborted();
    const url = new URL(input instanceof Request ? input.url : String(input), "https://browser-demo.invalid");
    const method = init?.method ?? "GET";
    const path = url.pathname;
    const json = (value: unknown, status = 200) => new Response(JSON.stringify(value), {
      status, headers: { "Content-Type": "application/json" },
    });
    this.advance();
    try {
      const body = init?.body === undefined ? {} : object(JSON.parse(String(init.body)));
      if (method === "GET" && path === "/v1/status") return json({ service: "Browser-only RAWES simulator", api_version: 1, run_id: GENERATION, cursor: this.cursor });
      if (method === "GET" && path === "/v1/mavlink/status") return json(this.status());
      if (method === "GET" && path === "/v1/csv") return json({ available: false, columns: [], rows_received: 0, latest: null, recent: [] });
      if (method === "GET" && path === "/v1/camera") {
        return json({
          now_ns: Math.round((this.epoch + this.now()) * 1e9), url: null,
          reason: "Demo only: the sample QR contains an example message, not a camera pairing URL. No phone connects and no video is captured.",
          qr_svg: CAMERA_QR_SVG, phones: [], videos: [], experiment_id: this.active?.id ?? null,
          gopro: { enabled: false, model: null, state: "disabled", error: null },
        });
      }
      if (method === "GET" && path === "/v1/diagnostics/events") return json({ records: [], next_cursor: this.cursor });
      if (method === "POST" && path === "/v1/journal/flush") return json({ cursor: this.cursor });
      if (method === "GET" && path === "/v1/mavlink/messages") {
        const expected = url.searchParams.get("expected_generation");
        if (expected && expected !== GENERATION) {
          return json({ error: "generation_changed", message: "Simulator generation changed", expected_generation: expected, current_generation: GENERATION, cursor: this.cursor }, 409);
        }
        if (url.searchParams.get("after") === this.cursor && Number(url.searchParams.get("wait_ms")) > 0) {
          await sleep(Math.min(50, Number(url.searchParams.get("wait_ms"))), signal ?? new AbortController().signal);
          signal?.throwIfAborted();
          this.advance();
        }
        return json(readJournal(this.journal, this.sequence, this.epoch + this.now(), url));
      }
      if (path === "/v1/experiment" && method === "GET") return json({ active: this.active });
      if (path === "/v1/experiment/finalization" && method === "GET") {
        return json({ finalization: [...this.finalizations.values()].reverse().find((job) => !job.acknowledged) ?? null });
      }
      const finalizationRoute = /^\/v1\/experiment\/([^/]+)\/finalization(?:\/(retry|acknowledge|cancel))?$/.exec(path);
      if (finalizationRoute) {
        const job = this.finalizations.get(decodeURIComponent(finalizationRoute[1]!));
        if (!job) throw new DemoRequestError("Unknown demo finalization", 404);
        const action = finalizationRoute[2];
        if ((!action && method !== "GET") || (action && method !== "POST")) throw new DemoRequestError("Unsupported method", 405);
        if (action === "cancel") {
          if (!job.complete) job.cancel_requested = true;
          for (const task of job.tasks) {
            if (!task.cancellable || !["pending", "running"].includes(task.state)) continue;
            task.state = "cancelled";
            task.phase = "Cancelled; browser memory retained, no data saved";
          }
        }
        if (action === "acknowledge") job.acknowledged = true;
        return json({ finalization: job });
      }
      if (path === "/v1/experiment/start" && method === "POST") {
        if (this.active) throw new DemoRequestError("An experiment is already running", 409);
        const name = text(body.name, "Experiment name");
        const time = Math.round((this.epoch + this.now()) * 1e9);
        this.active = {
          id: `demo-${++this.experimentNumber}`, stopping: false, name, description: typeof body.description === "string" ? body.description : "",
          run_id: GENERATION, started_at_ns: time, elapsed_ns: 0, start_cursor: this.cursor,
          directory: "browser memory only; not saved", telemetry_profile: text(body.telemetry_profile, "Telemetry profile"),
          clock_sync: { state: "synchronized", server: "simulated browser clock (no NTP)", offset_ns: 0, round_trip_ns: 0, stratum: 0, synchronized_at_ns: time },
          snapshot: { state: "capturing", error: null, parameter_count: null, scripts: [], completed_at_ns: null },
        };
        this.append("STATUSTEXT", this.model.text(`Demo experiment started: ${name}`), this.now());
        return json({ active: this.active });
      }
      if (path === "/v1/experiment/mark" && method === "POST") {
        const active = this.requireExperiment();
        const label = text(body.label, "Mark label");
        this.append("STATUSTEXT", this.model.text(`Experiment mark: ${label}`), this.now());
        return json({ label, cursor: this.cursor, elapsed_s: active.elapsed_ns / 1e9 });
      }
      if ((path === "/v1/experiment/prepare-stop" || path === "/v1/experiment/stop") && method === "POST") {
        const previous = typeof body.experiment_id === "string" ? this.savedExperiments.get(body.experiment_id) : null;
        if (previous && path.endsWith("/stop")) return json(previous);
        const active = this.requireExperiment();
        if (body.experiment_id !== active.id) throw new DemoRequestError("Experiment changed", 409);
        active.stopping = true;
        this.model.motorTarget = 0;
        this.model.motorControlId = crypto.randomUUID();
        if (path.endsWith("/prepare-stop")) {
          while (this.model.motorSpeed > 0) {
            await sleep(20, signal ?? new AbortController().signal);
            this.advance();
          }
          return json({ active });
        }
        if (this.model.armed || this.model.motorTarget > 0 || this.model.motorSpeed > 0 || this.model.rotorRpm > 1) {
          throw new DemoRequestError("Stop the motor, wait for spin-down and disarm before ending the experiment", 409);
        }
        const saved: SavedExperiment = {
          experiment: active, stopped_at_ns: Math.round((this.epoch + this.now()) * 1e9),
          end_cursor: this.cursor, record_count: this.sequence - Number(active.start_cursor.slice(3)), path: null,
        };
        this.active = null;
        this.savedExperiments.set(active.id, saved);
        this.finalizations.set(active.id, {
          experiment_id: active.id, name: active.name, directory: "Demo: browser memory only — no experiment data saved",
          complete: true, acknowledged: false, cancel_requested: false,
          tasks: [
            { id: "journal", label: "Simulated journal window", state: "complete", phase: "Simulated completion only; no data saved" },
            { id: "phones", label: "Phone recordings", state: "skipped", phase: "Demo: no phones connected or videos saved" },
            { id: "gopro", label: "GoPro", state: "skipped", phase: "Demo: GoPro disabled" },
            { id: "onboard_logs", label: "Onboard logs", state: "skipped", phase: "Demo: onboard downloads disabled" },
          ].map((task) => ({ ...task, state: task.state as "complete" | "skipped",
            received_bytes: 0, total_bytes: null, error: null, retryable: false, cancellable: false })),
        });
        return json(saved);
      }
      if (path === "/v1/motor" && method === "GET") return json(this.model.motorStatus(this.now()));
      if (path === "/v1/motor" && method === "PUT") {
        if (body.experiment_id !== this.requireExperiment().id) throw new DemoRequestError("Experiment changed", 409);
        this.requireChecks();
        if (!this.model.motorConnected || body.device_id !== "demo-motor") throw new DemoRequestError("Simulated motor is disconnected", 409);
        if (body.control_id !== this.model.motorControlId) throw new DemoRequestError("Motor control session changed; explicitly start again", 409);
        const speed = finite(body.speed_percent, "Speed", 0, 100);
        const lease = finite(body.timeout_ms, "Motor lease", 1, 2000);
        if (body.direction !== "forward" && body.direction !== "reverse") throw new DemoRequestError("Invalid direction");
        this.model.motorDirection = body.direction;
        this.model.motorTarget = speed;
        this.model.motorDeadline = this.now() + lease / 1000;
        return json(this.model.motorStatus(this.now()));
      }
      if (path === "/v1/motor/stop" && method === "POST") {
        this.model.motorTarget = 0;
        this.model.motorControlId = crypto.randomUUID();
        return json(this.model.motorStatus(this.now()));
      }
      if (path === "/v1/mavlink/parameters") {
        if (method === "GET") return json({ parameters: [...this.parameters.values()] });
        if (method === "POST" && Array.isArray(body.names)) {
          return json({ parameters: body.names.map((name) => this.getParameter(text(name, "Parameter name"))) });
        }
        if (method === "PUT" && Array.isArray(body.parameters)) {
          const parameters = body.parameters.map((entry) => {
            const parameter = object(entry);
            return this.parameterWrite(text(parameter.name, "Parameter name"), parameter);
          });
          for (const parameter of parameters) {
            this.parameters.set(parameter.name, parameter);
            this.publishParameter(parameter);
          }
          this.model.step(0, this.now());
          this.publish(this.now(), true);
          return json({ parameters });
        }
      }
      if (path.startsWith("/v1/mavlink/parameters/")) {
        const name = decodeURIComponent(path.slice("/v1/mavlink/parameters/".length));
        if (method === "GET") return json(this.getParameter(name));
        if (method === "PUT") {
          const parameter = this.parameterWrite(name, body);
          this.parameters.set(name, parameter);
          this.publishParameter(parameter);
          this.model.step(0, this.now());
          this.publish(this.now(), true);
          return json(parameter);
        }
      }
      if (path === "/v1/mavlink/message-rates" && method === "PUT") {
        for (const [name, rate] of Object.entries(body)) if (rate !== null) finite(rate, `${name} rate`, 0, 300);
        for (const [name, rate] of Object.entries(body)) this.rates.set(name, rate === null ? null : finite(rate, name));
        return json(Object.fromEntries(this.rates));
      }
      if (path === "/v1/mavlink/commands" && method === "POST") return json(this.command(body));
      if (path === "/v1/mavlink/messages" && method === "POST") {
        if (body.message !== "NAMED_VALUE_FLOAT") throw new DemoRequestError("Simulator supports named-value control inputs only", 422);
        const fields = object(body.fields);
        const name = text(fields.name, "Input name");
        const limits = INPUT_LIMITS[name];
        if (!limits) throw new DemoRequestError(`Unsupported simulator input: ${name}`, 422);
        const value = finite(fields.value, name, limits[0], limits[1]);
        const after = this.cursor;
        this.model.setInput(name, value, this.now());
        this.append("NAMED_VALUE_FLOAT", { ...fields, time_boot_ms: Math.round(this.now() * 1000) }, this.now(), "tx");
        return json({ after_cursor: after });
      }
      throw new DemoRequestError(`Unsupported simulator endpoint: ${method} ${path}`, 404);
    } catch (error) {
      if (!(error instanceof DemoRequestError) && !(error instanceof SyntaxError)) throw error;
      return json({ message: error.message }, error instanceof DemoRequestError ? error.status : 400);
    }
  };
}
