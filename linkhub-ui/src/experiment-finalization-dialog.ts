import type { ExperimentController } from "./experiment";

/** Separate from the start dialog so a reload can reopen the server-owned job. */
export class ExperimentFinalizationDialog {
  private readonly dialog = document.createElement("dialog");
  private readonly title = document.createElement("h2");
  private readonly safety = document.createElement("p");
  private readonly destination = document.createElement("p");
  private readonly directoryLink = document.createElement("a");
  private readonly error = document.createElement("p");
  private readonly tasks = document.createElement("ul");
  private readonly retryStatus = document.createElement("button");
  private readonly retryArtifacts = document.createElement("button");
  private readonly retrySafety = document.createElement("button");
  private readonly cancelRemaining = document.createElement("button");
  private readonly cancellation = document.createElement("p");
  private readonly acknowledge = document.createElement("button");
  private readonly unsubscribe: () => void;

  constructor(private readonly experiment: ExperimentController) {
    this.dialog.className = "experiment-dialog experiment-finalization";
    this.title.id = "experiment-finalization-title";
    this.dialog.setAttribute("aria-labelledby", this.title.id);
    this.error.setAttribute("role", "alert");
    this.safety.setAttribute("aria-live", "polite");
    this.destination.className = "finalization-destination";
    this.directoryLink.textContent = "Open saved data directory";
    this.directoryLink.target = "_blank";
    this.directoryLink.rel = "noopener";
    this.retryStatus.textContent = "Retry status";
    this.retryArtifacts.textContent = "Retry failed artifacts";
    this.retrySafety.textContent = "Retry safety shutdown";
    this.cancelRemaining.textContent = "Cancel remaining tasks";
    this.acknowledge.textContent = "Acknowledge / close";
    for (const button of [this.retryStatus, this.retryArtifacts, this.retrySafety, this.cancelRemaining, this.acknowledge]) {
      button.type = "button";
      button.className = "experiment-button cancel";
    }
    this.retryStatus.addEventListener("click", () => { void experiment.finalization.refresh(); });
    this.retryArtifacts.addEventListener("click", () => { void experiment.finalization.retry(); });
    this.retrySafety.addEventListener("click", () => { void experiment.stop().catch(() => undefined); });
    this.cancelRemaining.addEventListener("click", () => { void experiment.finalization.cancel(); });
    this.acknowledge.addEventListener("click", () => { void experiment.finalization.acknowledge(); });
    this.dialog.addEventListener("cancel", (event) => event.preventDefault());
    this.dialog.append(this.title, this.safety, this.destination, this.error, this.tasks, this.directoryLink,
      this.cancellation, this.cancelRemaining, this.retryStatus, this.retryArtifacts, this.retrySafety, this.acknowledge);
    document.body.append(this.dialog);
    this.unsubscribe = experiment.onChange(() => this.render());
    this.render();
  }

  dispose(): void {
    this.unsubscribe();
    this.dialog.remove();
  }

  private render(): void {
    const state = this.experiment.finalization;
    if (!state.visible) {
      if (this.dialog.open) this.dialog.close();
      return;
    }
    const failed = state.job?.tasks.some(({ state }) => state === "failed");
    const cancelled = state.job?.tasks.some(({ state }) => state === "cancelled");
    const journalFailed = state.job?.tasks.some(({ id, state }) => id === "journal" && state === "failed");
    this.title.textContent = state.safetyError ? "Safety shutdown unsuccessful"
      : state.terminal ? journalFailed ? "Experiment finished with save errors"
        : failed ? "Saved with artifact errors" : cancelled ? "Experiment finished with cancelled artifacts" : "Experiment finished"
        : "Finishing experiment…";
    this.safety.textContent = state.safetyError
      ? `Safety shutdown failed: ${state.safetyError}. Experiment not confirmed safe; retry shutdown.`
      : state.safety ?? "Resuming server artifact finalization; physical Stop will not be repeated.";
    this.destination.textContent = state.job
      ? `${state.job.name} — ${state.job.directory}` : "Destination and artifact status pending from LinkHub…";
    const url = state.directoryUrl;
    this.directoryLink.hidden = url === null;
    if (url) this.directoryLink.href = url;
    else this.directoryLink.removeAttribute("href");
    this.error.textContent = state.error;
    this.error.hidden = !state.error;
    this.tasks.replaceChildren(...(state.job?.tasks ?? []).map((task) => {
      const row = document.createElement("li");
      row.className = `artifact-${task.state}`;
      const label = document.createElement("p");
      label.textContent = `${task.label}: ${task.state} — ${task.phase}`
        + (task.error ? ` — ${task.error}` : "")
        + (task.state === "cancelled" ? ` — ${task.received_bytes.toLocaleString()} bytes retained` : "");
      row.append(label);
      if (task.state === "pending" || task.state === "running") {
        const progress = document.createElement("progress");
        progress.setAttribute("aria-label", task.label);
        if (task.total_bytes !== null && task.total_bytes > 0) {
          progress.max = task.total_bytes;
          progress.value = task.received_bytes;
        }
        const bytes = document.createElement("span");
        bytes.textContent = task.total_bytes !== null
          ? ` ${task.received_bytes.toLocaleString()} / ${task.total_bytes.toLocaleString()} bytes`
            + (task.total_bytes > 0 ? ` (${Math.min(100, Math.round(task.received_bytes / task.total_bytes * 100))}%)` : "")
          : ` ${task.received_bytes.toLocaleString()} bytes — awaiting completion (total unknown)`;
        row.append(progress, bytes);
      }
      return row;
    }));
    this.retryStatus.hidden = !state.error;
    this.retryStatus.disabled = state.busy;
    this.retryArtifacts.hidden = Boolean(state.safetyError) || !((state.terminal && state.job?.tasks.some((task) => (task.state === "failed" || task.state === "cancelled") && task.retryable))
      || state.saveUnconfirmed || (state.error && state.artifactsStarted && !state.job));
    this.retryArtifacts.disabled = state.busy;
    this.retrySafety.hidden = !state.safetyError;
    this.retrySafety.disabled = this.experiment.stage !== "stop-failed" && this.experiment.stage !== "running";
    this.acknowledge.disabled = !state.canAcknowledge;
    this.cancelRemaining.hidden = !state.job || state.terminal;
    this.cancelRemaining.textContent = state.job?.cancel_requested ? "Cancellation requested" : "Cancel remaining tasks";
    this.cancelRemaining.disabled = !state.canCancel;
    this.cancellation.hidden = !state.job;
    this.cancellation.textContent = (state.job?.cancel_requested
      ? state.terminal ? "Cancellation request settled. " : "Cancellation requested; waiting for tasks to settle. " : "")
      + "Cancel remaining tasks cancels the whole finalization. Motor shutdown, safe-off, journal saving and camera stop must finish safely; remaining uploads/downloads are cancelled together. Already saved files are kept.";
    if (!this.dialog.open) this.dialog.showModal();
  }
}
