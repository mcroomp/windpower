import type { LinkHubApi } from "./api";
import type { ExperimentController } from "./experiment";
import type { MotorStatus } from "./types";

const LEASE_MS = 2_000;
const RENEW_MS = 500;

export class MotorPanel {
  private opened = false;
  private busy = 0;
  private pending = Promise.resolve();
  private timer: ReturnType<typeof setTimeout> | undefined;
  private status: MotorStatus | null = null;
  private ownedDevice: string | null = null;
  private ownedConnection: string | null = null;
  private leaseExperimentId: string | null = null;
  private leaseDeadline = 0;
  private revision = 0;
  private pollEpoch = 0;
  private error: string | null = null;
  private readonly speed: HTMLInputElement;
  private readonly speedValue: HTMLOutputElement;
  private readonly onButton: HTMLButtonElement;
  private readonly offButton: HTMLButtonElement;
  private readonly state: HTMLElement;
  private readonly experimentHint: HTMLElement;
  private readonly disposeExperiment: () => void;
  private readonly hide = () => {
    if (document.hidden && this.ownedDevice) void this.stop();
  };
  private readonly leave = () => {
    if (this.ownedDevice) void this.stop();
  };
  private readonly escape = (event: KeyboardEvent) => {
    if (this.opened && event.key === "Escape" && this.ownedDevice) void this.stop();
  };

  constructor(
    root: HTMLElement,
    private readonly api: Pick<LinkHubApi, "motorStatus" | "runMotor" | "stopMotor">,
    private readonly write: (message: string, kind?: "info" | "error") => void,
    private readonly experiment: Pick<ExperimentController, "controlsReady" | "motorLeaseExperimentId" | "requireActive" | "onChange">,
  ) {
    root.innerHTML = `
      <div class="motor-head" data-panel-summary>
        <span data-role="state" role="status">Not connected</span>
        <label><span class="motor-speed-label">Speed</span><input data-role="speed" aria-label="Motor speed (%)"
          type="range" min="0" max="100" step="1" value="10">
          <output data-role="speed-value">10%</output></label>
        <button data-role="on" type="button" aria-label="Start motor">Start</button>
        <button data-role="off" class="motor-off" type="button" aria-label="Stop motor">Stop</button></div>
      <p class="motor-warning">External bench drive. Secure the mechanism and keep clear.
        Speed is a percentage, not an RPM setpoint.</p>
      <p data-role="experiment-hint" class="motor-experiment-hint">Starting the motor requires a verified experiment snapshot and video check.</p>
      <small>LinkHub automatically connects when exactly one matching Bluetooth motor is found.
        Connecting or reconnecting leaves the motor off; press Start explicitly.
        A 2 s lease is renewed every 500 ms while this visible panel owns the motor.
        All speed changes use a server-side smooth profile (5 s full scale).
        Hiding the tab or lease expiry ramps down, not an immediate stop.
        Collapsing details keeps the visible controls and motor lease active.</small>`;
    const element = <T extends HTMLElement>(role: string): T => {
      const found = root.querySelector<T>(`[data-role="${role}"]`);
      if (!found) throw new Error(`Missing motor element ${role}`);
      return found;
    };
    this.speed = element("speed");
    this.speedValue = element("speed-value");
    this.onButton = element("on");
    this.offButton = element("off");
    this.state = element("state");
    this.experimentHint = element("experiment-hint");
    this.disposeExperiment = experiment.onChange(() => {
      if (this.ownedDevice && experiment.motorLeaseExperimentId !== this.leaseExperimentId) {
        this.ownedDevice = null;
        this.revision += 1;
      }
      this.render();
    });
    this.onButton.addEventListener("click", () => void this.turnOn());
    this.offButton.addEventListener("click", () => void this.stop());
    this.speed.addEventListener("input", () => this.render());
    this.speed.addEventListener("change", () => {
      if (this.ownedDevice) void (Number(this.speed.value) === 0 ? this.stop() : this.renew());
    });
    document.addEventListener("visibilitychange", this.hide);
    window.addEventListener("pagehide", this.leave);
    window.addEventListener("keydown", this.escape);
    this.render();
  }

  get isOpen(): boolean { return this.opened; }

  open(): void {
    if (this.opened) return;
    this.opened = true;
    void this.poll(++this.pollEpoch);
  }

  close(): void {
    this.opened = false;
    this.pollEpoch += 1;
    clearTimeout(this.timer);
    if (this.ownedDevice) void this.stop();
  }

  dispose(): void {
    this.close();
    this.disposeExperiment();
    document.removeEventListener("visibilitychange", this.hide);
    window.removeEventListener("pagehide", this.leave);
    window.removeEventListener("keydown", this.escape);
  }

  turnOn(): Promise<void> {
    const revision = this.revision;
    return this.run(async () => {
      if (revision !== this.revision) return;
      await this.experiment.requireActive("Motor turn on");
      const experimentId = this.experiment.motorLeaseExperimentId;
      const status = await this.api.motorStatus();
      this.update(status);
      if (!this.opened || document.hidden) throw new Error("Keep the motor panel visible to turn on");
      if (!status.available || !status.connected || !status.device_id || !status.control_id) {
        throw new Error("Wait for LinkHub to connect to the Bluetooth motor");
      }
      if (status.running) throw new Error("Motor is already running; stop it before taking control");
      if (Number(this.speed.value) === 0) throw new Error("Choose a speed above 0%");
      if (revision !== this.revision) return;
      if (experimentId === null || experimentId !== this.experiment.motorLeaseExperimentId || !this.experiment.controlsReady) {
        throw new Error("Experiment changed or is not verified; turn on again after checks pass");
      }
      this.leaseExperimentId = experimentId;
      this.ownedDevice = status.device_id;
      this.ownedConnection = status.control_id;
      await this.sendRun(revision, true);
    });
  }

  stop(): Promise<void> {
    this.ownedDevice = null;
    this.revision += 1;
    return this.run(async () => this.update(await this.api.stopMotor()));
  }

  private renew(): Promise<void> {
    return this.run(async () => {
      if (this.ownedDevice) await this.sendRun(this.revision);
    }, false);
  }

  private async sendRun(revision: number, initial = false): Promise<void> {
    const started = performance.now();
    if (revision !== this.revision || !this.ownedDevice || !this.ownedConnection) return;
    if (this.leaseExperimentId === null || this.experiment.motorLeaseExperimentId !== this.leaseExperimentId) {
      throw new Error("Experiment changed or ended; motor lease ended");
    }
    if (!this.opened || document.hidden || (!initial && started >= this.leaseDeadline)) {
      throw new Error("Motor lease ended; turn on explicitly to restart");
    }
    const speed = Number(this.speed.value);
    if (!Number.isInteger(speed) || speed < 1 || speed > 100) throw new Error("Speed must be 1..100%");
    const direction = this.status?.available ? this.status.direction : "forward";
    const status = await this.api.runMotor(this.ownedDevice, this.ownedConnection, speed, direction, LEASE_MS, this.leaseExperimentId);
    this.update(status);
    if (revision !== this.revision) return;
    if (!status.available || !status.connected || !status.running || status.stopping
      || status.device_id !== this.ownedDevice || status.control_id !== this.ownedConnection) {
      throw new Error("Motor did not confirm the requested running state");
    }
    this.leaseDeadline = started + LEASE_MS;
  }

  private async poll(epoch: number): Promise<void> {
    if (!this.opened || epoch !== this.pollEpoch) return;
    if (this.busy === 0) {
      await this.run(async () => {
        const status = await this.api.motorStatus();
        this.update(status);
        if (!this.ownedDevice) return;
        if (!this.opened || document.hidden || performance.now() >= this.leaseDeadline
          || !status.available || !status.connected || !status.running || status.stopping
          || status.device_id !== this.ownedDevice || status.control_id !== this.ownedConnection) {
          this.ownedDevice = null;
          this.revision += 1;
          this.update(await this.api.stopMotor());
          return;
        }
        if (Number(this.speed.value) === 0) {
          this.ownedDevice = null;
          this.update(await this.api.stopMotor());
          return;
        }
        await this.sendRun(this.revision);
      }, false);
    }
    if (this.opened && epoch === this.pollEpoch) this.timer = setTimeout(() => void this.poll(epoch), RENEW_MS);
  }

  private run(action: () => Promise<void>, foreground = true): Promise<void> {
    if (foreground) {
      this.busy += 1;
      this.error = null;
      this.render();
    }
    const task = this.pending.then(action).catch(async (error: unknown) => {
      const owned = this.ownedDevice !== null;
      this.ownedDevice = null;
      this.revision += 1;
      const message = error instanceof Error ? error.message : String(error);
      if (this.error !== message) this.write(`Motor: ${message}`, "error");
      this.error = message;
      if (owned) {
        try {
          this.update(await this.api.stopMotor());
        } catch (stopError) {
          this.write(`Motor stop failed; lease must expire: ${stopError instanceof Error ? stopError.message : String(stopError)}`, "error");
        }
      }
    }).finally(() => {
      if (foreground) this.busy -= 1;
      this.render();
    });
    this.pending = task;
    return task;
  }

  private update(status: MotorStatus): void {
    if (status.available && status.connected && this.status?.available
      && status.control_id !== this.status.control_id) {
      this.error = null;
    }
    if (this.ownedDevice && status.available
      && (status.device_id !== this.ownedDevice || status.control_id !== this.ownedConnection)) {
      this.ownedDevice = null;
      this.ownedConnection = null;
      this.leaseDeadline = 0;
      this.revision += 1;
    }
    if (!status.available || !status.connected) {
      if (this.status?.available && this.status.connected && status.available) {
        this.write("Motor: Bluetooth disconnected; motor state is unconfirmed. LinkHub will retry connection; explicit Start is required.", "error");
      }
      if (this.ownedDevice) {
        this.ownedDevice = null;
        this.leaseDeadline = 0;
        this.revision += 1;
      }
    }
    this.status = status;
  }

  private render(): void {
    const status = this.status;
    const available = status?.available === true;
    const connected = available && status.connected;
    const running = connected && status.running;
    const busy = this.busy > 0;
    const speedText = `${this.speed.value}%`;
    if (this.speedValue.textContent !== speedText) this.speedValue.textContent = speedText;
    const disconnected = available && !connected;
    const detail = this.error ?? (available ? status.error : null);
    const stateText = disconnected
      ? `Disconnected - LinkHub is retrying connection; motor state unconfirmed.${detail ? ` ${detail}` : ""}`
      : this.error
      ?? (available ? status.error : null)
      ?? (status?.available === false ? "Motor backend disabled in LinkHub" : !status ? "Loading"
        : status.available && status.stopping ? `STOPPING - ${status.speed_percent}%`
        : running ? `ON - ${status.speed_percent}% -> ${status.target_speed_percent}%${this.ownedDevice ? "" : " (another client)"}`
        : connected ? `OFF - ${status.device}` : "Disconnected");
    if (this.state.textContent !== stateText) this.state.textContent = stateText;
    this.state.title = stateText;
    this.onButton.title = this.experiment.controlsReady
      ? "Start the connected motor at the selected speed"
      : "Start an experiment and wait for snapshot and video checks";
    this.state.classList.toggle("error", disconnected || Boolean(this.error || (available && status.error)));
    this.experimentHint.hidden = this.experiment.controlsReady;
    this.onButton.disabled = !this.experiment.controlsReady || !connected || busy || running
      || !status?.available || !status.control_id || Number(this.speed.value) === 0;
    this.offButton.disabled = !connected;
    this.speed.disabled = !connected || busy || (running && !this.ownedDevice);
  }
}
