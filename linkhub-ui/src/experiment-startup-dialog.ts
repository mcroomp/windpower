import type { ExperimentController } from "./experiment";

export class ExperimentStartupDialog {
  private readonly dialog = document.createElement("dialog");
  private readonly title = document.createElement("h2");
  private readonly status = document.createElement("p");
  private readonly checks = document.createElement("ul");
  private readonly error = document.createElement("p");
  private readonly actions = document.createElement("div");
  private readonly stop = document.createElement("button");
  private readonly close = document.createElement("button");
  private readonly unsubscribe: () => void;
  private submitting = false;
  private startError: string | null = null;
  private statusError: string | null = null;
  private sawActive = false;

  constructor(private readonly experiment: ExperimentController) {
    this.dialog.className = "experiment-dialog experiment-startup";
    this.title.id = "experiment-startup-title";
    this.title.textContent = "Starting experiment…";
    this.dialog.setAttribute("aria-labelledby", this.title.id);
    this.status.setAttribute("aria-live", "polite");
    this.checks.setAttribute("aria-live", "polite");
    this.error.className = "experiment-error";
    this.error.setAttribute("role", "alert");
    this.actions.className = "experiment-dialog-actions";
    this.stop.type = this.close.type = "button";
    this.stop.className = this.close.className = "experiment-button cancel";
    this.stop.textContent = "Stop experiment";
    this.close.textContent = "Close";
    this.stop.addEventListener("click", () => {
      this.dialog.close();
      void experiment.stop().catch(() => undefined);
    });
    this.close.addEventListener("click", () => this.dialog.close());
    this.dialog.addEventListener("cancel", (event) => event.preventDefault());
    this.actions.append(this.close, this.stop);
    this.dialog.append(this.title, this.status, this.checks, this.error, this.actions);
    document.body.append(this.dialog);
    this.unsubscribe = experiment.onChange(() => this.render());
  }

  begin(): void {
    this.submitting = true;
    this.startError = null;
    this.statusError = null;
    this.sawActive = false;
    this.render();
    this.dialog.showModal();
  }

  started(): void {
    this.submitting = false;
    this.render();
  }

  failed(error: unknown): void {
    this.submitting = false;
    this.startError = error instanceof Error ? error.message : String(error);
    this.render();
  }

  statusResult(error: unknown | null): void {
    this.statusError = error === null ? null : error instanceof Error ? error.message : String(error);
    this.render();
  }

  dispose(): void {
    this.unsubscribe();
    this.dialog.remove();
  }

  private render(): void {
    const active = this.experiment.active;
    if (active) this.sawActive = true;
    if (this.experiment.finalization.visible) {
      if (this.dialog.open) this.dialog.close();
      return;
    }
    if (!this.submitting && !this.startError && !this.statusError && this.experiment.controlsReady) {
      if (this.dialog.open) this.dialog.close();
      return;
    }
    this.status.textContent = active
      ? "Experiment started. Arming and motor starts remain locked until all checks pass."
      : "Starting experiment and checking connected cameras…";
    const rows: { text: string; pending: boolean }[] = [];
    if (active) {
      rows.push({ text: active.clock_sync.state === "synchronized"
        ? "Clock: synchronized"
        : `Clock: failed — ${active.clock_sync.error}`, pending: false });
      const snapshot = active.snapshot;
      rows.push({ text: snapshot.state === "complete" ? "Vehicle snapshot: complete"
        : snapshot.state === "failed" ? `Vehicle snapshot: failed — ${snapshot.error ?? "unknown error"}`
          : "Vehicle snapshot: capturing parameters and scripts", pending: snapshot.state === "capturing" });
      rows.push({ text: `Video: ${this.experiment.videoCheck.detail}`,
        pending: this.experiment.videoCheck.state === "pending" });
    } else if (this.submitting) {
      rows.push({ text: "Start request: waiting for LinkHub", pending: true });
    }
    this.checks.replaceChildren(...rows.map(({ text, pending }) => {
      const row = document.createElement("li");
      row.textContent = text;
      if (pending) {
        const progress = document.createElement("progress");
        progress.setAttribute("aria-label", text);
        row.append(progress);
      }
      return row;
    }));
    const failure = this.startError ?? (this.statusError ? `Experiment status unavailable: ${this.statusError}`
      : this.sawActive && !active && !this.submitting ? "Experiment is no longer active." : null);
    this.error.textContent = failure ?? "";
    this.error.hidden = !failure;
    const checkFailed = active?.clock_sync.state === "failed" || active?.snapshot.state === "failed"
      || (active !== null && this.experiment.videoCheck.state === "failed");
    this.close.hidden = this.submitting || !(failure || checkFailed);
    this.stop.hidden = this.submitting || !active || !this.experiment.running;
  }
}
