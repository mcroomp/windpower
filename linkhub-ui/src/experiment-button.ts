import { formatElapsed, type ExperimentController, type ExperimentStage } from "./experiment";
import { ExperimentFinalizationDialog } from "./experiment-finalization-dialog";
import { ExperimentStartupDialog } from "./experiment-startup-dialog";

const REFRESH_MS = 2_000;

const STAGE_LABELS: Record<Exclude<ExperimentStage, "idle" | "running">, string> = {
  starting: "Starting experiment…",
  "stopping-motor": "Stopping motor…",
  "spin-down": "Rotor spin-down…",
  disarming: "Safe-off…",
  saving: "Saving log…",
  "stop-failed": "Retry experiment stop",
};

export class ExperimentButton {
  private readonly tick: ReturnType<typeof setInterval>;
  private readonly poll: ReturnType<typeof setInterval>;
  private readonly unsubscribe: () => void;
  private readonly finalizationDialog: ExperimentFinalizationDialog;
  private readonly startupDialog: ExperimentStartupDialog;
  private finalizationError: string | null = null;

  constructor(
    private readonly button: HTMLButtonElement,
    private readonly dialog: HTMLDialogElement,
    private readonly experiment: ExperimentController,
    private readonly write: (message: string, kind?: "info" | "error") => void,
  ) {
    this.finalizationDialog = new ExperimentFinalizationDialog(experiment);
    this.startupDialog = new ExperimentStartupDialog(experiment);
    const form = this.element<HTMLFormElement>("#experiment-form");
    const name = this.element<HTMLInputElement>("#experiment-name");
    const description = this.element<HTMLTextAreaElement>("#experiment-description");
    const error = this.element<HTMLElement>("#experiment-error");
    const confirm = this.element<HTMLButtonElement>("#experiment-confirm");
    this.element<HTMLButtonElement>("#experiment-cancel").addEventListener("click", () => dialog.close());

    button.addEventListener("click", () => {
      if (experiment.running || experiment.stage === "stop-failed") {
        void experiment.stop().catch(() => undefined);
      } else if (experiment.stage === "idle") {
        error.hidden = true;
        dialog.showModal();
        name.focus();
      }
    });
    form.addEventListener("submit", (event) => {
      event.preventDefault();
      confirm.disabled = true;
      error.hidden = true;
      dialog.close();
      this.startupDialog.begin();
      experiment.start(name.value, description.value).then(() => {
        name.value = "";
        description.value = "";
        this.startupDialog.started();
      }, (failure: unknown) => {
        this.startupDialog.failed(failure);
      }).finally(() => {
        confirm.disabled = false;
      });
    });

    this.unsubscribe = experiment.onChange(() => this.render());
    this.tick = setInterval(() => this.render(), 1_000);
    this.poll = setInterval(() => {
      void this.refresh();
      void this.experiment.refreshOnboardLogs();
      void this.refreshFinalization();
    }, REFRESH_MS);
    this.render();
    void this.refresh();
    void this.refreshFinalization();
  }

  dispose(): void {
    clearInterval(this.tick);
    clearInterval(this.poll);
    this.unsubscribe();
    this.finalizationDialog.dispose();
    this.startupDialog.dispose();
  }

  private async refresh(): Promise<void> {
    try {
      await this.experiment.refresh();
      this.startupDialog.statusResult(null);
    } catch (error) {
      this.startupDialog.statusResult(error);
      this.write(`Experiment status unavailable: ${error instanceof Error ? error.message : String(error)}`, "error");
    }
  }

  private async refreshFinalization(): Promise<void> {
    await this.experiment.finalization.refresh();
    const error = this.experiment.finalization.error;
    if (error && error !== this.finalizationError) this.write(error, "error");
    this.finalizationError = error;
  }

  private render(): void {
    const active = this.experiment.active;
    const stage = this.experiment.stage;
    let text: string;
    let state: "start" | "stop" | "stopping";
    if (active && (stage === "running" || stage === "stop-failed")) {
      text = `${stage === "stop-failed" ? "Retry stop" : "■ Stop"}  ${formatElapsed(this.experiment.elapsedMilliseconds)}`;
      state = "stop";
    } else if (stage !== "idle" && stage !== "running") {
      text = STAGE_LABELS[stage];
      state = "stopping";
    } else {
      text = "▶ Start Experiment";
      state = "start";
    }
    if (this.button.textContent !== text) this.button.textContent = text;
    this.button.className = `experiment-button ${state}`;
    this.button.disabled = state === "stopping" || (state === "start" && this.experiment.finalization.visible);
    this.button.title = active
      ? `${active.name}${active.description ? `\n${active.description}` : ""}\nStop: motor ramp-down, rotor spin-down, safe-off, save log`
      : "Arm and motor actions are disabled until an experiment is started";
  }

  private element<T extends Element>(selector: string): T {
    const found = this.dialog.querySelector<T>(selector);
    if (!found) throw new Error(`Missing experiment element ${selector}`);
    return found;
  }
}
