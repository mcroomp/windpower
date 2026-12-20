import type { LinkHubApi } from "./api";
import type { ExperimentFinalization } from "./types";

type FinalizationApi = Pick<LinkHubApi, "latestExperimentFinalization" | "experimentFinalization"
  | "retryExperimentFinalization" | "acknowledgeExperimentFinalization" | "experimentFilesUrl" | "cancelExperimentFinalization">;

/** Artifact recovery never invokes physical shutdown or camera commands. */
export class ExperimentFinalizer {
  job: ExperimentFinalization | null = null;
  visible = false;
  safety: string | null = null;
  safetyError: string | null = null;
  error: string | null = null;
  busy = false;
  discovered = false;
  noDataSaved = false;
  saveUnconfirmed = false;
  private id: string | null = null;
  private request: Promise<void> | null = null;
  private revision = 0;

  constructor(private readonly api: FinalizationApi, private readonly changed: () => void) {}

  get terminal(): boolean {
    return this.job?.complete === true
      && this.job.tasks.every(({ state }) => ["complete", "skipped", "failed", "cancelled"].includes(state));
  }

  get canAcknowledge(): boolean {
    return this.terminal && !this.busy && !this.error && !this.safetyError && !this.saveUnconfirmed;
  }

  get artifactsStarted(): boolean {
    return this.id !== null;
  }

  get directoryUrl(): string | null {
    return this.job && !this.noDataSaved ? this.api.experimentFilesUrl(this.job.experiment_id) : null;
  }

  get canCancel(): boolean {
    return !this.busy && !this.safetyError && !this.saveUnconfirmed
      && this.job !== null && !this.job.complete && !this.job.cancel_requested;
  }

  begin(): void {
    this.revision++;
    this.job = null;
    this.id = null;
    this.noDataSaved = false;
    this.saveUnconfirmed = false;
    this.visible = true;
    this.safetyError = null;
    this.error = null;
    this.safety = "Stopping motor…";
    this.changed();
  }

  stage(detail: string): void {
    this.safety = detail;
    this.changed();
  }

  failSafety(error: unknown): void {
    this.visible = true;
    this.safetyError = String(error instanceof Error ? error.message : error);
    this.changed();
  }

  beginArtifacts(id: string): void {
    this.id = id;
    this.safety = "Motor stop, rotor spin-down and safe-off complete.";
    this.changed();
  }

  failArtifacts(error: unknown): void {
    this.saveUnconfirmed = true;
    this.error = `Safety shutdown complete, but saving/finalization is unconfirmed: ${error instanceof Error ? error.message : String(error)}. Retry status or failed artifacts; physical Stop will not be repeated.`;
    this.changed();
  }

  async saved(id: string, path?: string | null): Promise<void> {
    this.saveUnconfirmed = false;
    this.noDataSaved = path === null;
    this.beginArtifacts(id);
    if (this.request) await this.request;
    await this.refresh();
  }

  refresh(): Promise<void> {
    if (this.request) return this.request;
    if (this.busy) return Promise.resolve();
    if (this.safetyError || (this.safety && !this.id) || (this.terminal && !this.error)) return Promise.resolve();
    const revision = this.revision;
    this.request = this.perform(async () => {
      const job = this.id
        ? await this.api.experimentFinalization(this.id)
        : await this.api.latestExperimentFinalization();
      if (revision !== this.revision) return;
      this.discovered = true;
      if (job) {
        if (job.acknowledged) {
          this.dismiss();
        } else {
          this.job = job;
          this.id = job.experiment_id;
          this.visible = true;
          if (job.tasks.some((task) => task.id === "journal" && task.state === "complete")) {
            this.saveUnconfirmed = false;
          }
        }
      } else if (!this.id) {
        this.visible = false;
      }
    }).finally(() => { this.request = null; });
    return this.request;
  }

  retry(): Promise<void> {
    if (!this.id || this.busy || this.safetyError) return Promise.resolve();
    return this.perform(async () => {
      this.job = await this.api.retryExperimentFinalization(this.id!);
      if (this.job.tasks.some((task) => task.id === "journal" && task.state === "complete")) {
        this.saveUnconfirmed = false;
      }
    });
  }

  cancel(): Promise<void> {
    if (!this.id || !this.canCancel) return Promise.resolve();
    return this.perform(async () => {
      this.job = await this.api.cancelExperimentFinalization(this.id!);
    });
  }

  acknowledge(): Promise<void> {
    if (!this.id || !this.canAcknowledge) return Promise.resolve();
    return this.perform(async () => {
      const job = await this.api.acknowledgeExperimentFinalization(this.id!);
      if (!job.acknowledged) throw new Error("Server has not acknowledged finalization");
      this.dismiss();
    });
  }

  private dismiss(): void {
    this.job = null;
    this.id = null;
    this.visible = false;
    this.safety = null;
    this.safetyError = null;
    this.saveUnconfirmed = false;
  }

  private async perform(operation: () => Promise<void>): Promise<void> {
    const revision = this.revision;
    this.busy = true;
    this.changed();
    try {
      await operation();
      if (revision === this.revision) this.error = null;
    } catch (error) {
      if (revision !== this.revision) return;
      const needsConfirmation = this.visible || this.id !== null || !this.discovered;
      this.error = `Finalization status/action unavailable: ${error instanceof Error ? error.message : String(error)}.`
        + (needsConfirmation ? " Retry status; artifact completion is unconfirmed." : "");
      this.visible = needsConfirmation;
    } finally {
      this.busy = false;
      this.changed();
    }
  }
}
