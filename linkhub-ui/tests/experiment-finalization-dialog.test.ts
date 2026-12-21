import { afterEach, describe, expect, it, vi } from "vitest";
import type { ExperimentController } from "../src/experiment";
import { ExperimentFinalizer } from "../src/experiment-finalization";
import { ExperimentFinalizationDialog } from "../src/experiment-finalization-dialog";
import type { ExperimentFinalization } from "../src/types";

class Element extends EventTarget {
  textContent: string | null = "";
  className = "";
  id = "";
  type = "";
  hidden = false;
  disabled = false;
  open = false;
  max = 1;
  value?: number;
  children: Element[] = [];
  constructor(readonly tag: string) { super(); }
  setAttribute() {}
  removeAttribute() {}
  append(...children: Element[]) { this.children.push(...children); }
  replaceChildren(...children: Element[]) { this.children = children; }
  showModal() { this.open = true; }
  close() { this.open = false; }
  remove() {}
}

function fixture() {
  const body = new Element("body");
  vi.stubGlobal("document", { body, createElement: (tag: string) => new Element(tag) });
  const job: ExperimentFinalization = {
    experiment_id: "run", name: "Run", directory: "experiments/run", complete: false, acknowledged: false, cancel_requested: false,
    tasks: ["phone:one", "onboard_logs"].map((id, index) => ({
      id, label: id, state: "running", phase: "finalizing", received_bytes: 50,
      total_bytes: index ? null : 100, error: null, retryable: false, cancellable: true,
    })),
  };
  const api = {
    experimentFilesUrl: (id: string) => `/v1/experiment/${encodeURIComponent(id)}/files`,
    cancelExperimentFinalization: vi.fn(async () => {
      job.cancel_requested = true;
      return structuredClone(job);
    }),
    latestExperimentFinalization: vi.fn(async () => structuredClone(job)),
    experimentFinalization: vi.fn(async () => structuredClone(job)),
    retryExperimentFinalization: vi.fn(async () => structuredClone(job)),
    acknowledgeExperimentFinalization: vi.fn(async () => ({ ...job, acknowledged: true })),
  };
  let render = () => {};
  const state = new ExperimentFinalizer(api, () => render());
  const stop = vi.fn(async () => {});
  const modal = new ExperimentFinalizationDialog({
    finalization: state, stage: "stop-failed", stop,
    onChange: (listener: () => void) => { render = listener; return () => {}; },
  } as unknown as ExperimentController);
  const dialog = body.children[0]!;
  const button = (text: string) => dialog.children.find((child) => child.textContent === text)!;
  return { job, api, state, modal, dialog, button, stop };
}

afterEach(() => vi.unstubAllGlobals());

describe("end-experiment dialog", () => {
  it("shows safety first, cannot escape, and remains open for late phone/log completion", async () => {
    const { state, job, api, modal, dialog, button } = fixture();
    state.begin();
    expect(dialog.open).toBe(true);
    expect(dialog.children[1]!.textContent).toContain("Stopping motor");
    const cancel = new Event("cancel", { cancelable: true });
    dialog.dispatchEvent(cancel);
    expect(cancel.defaultPrevented).toBe(true);
    await state.saved("run");
    expect(button("Acknowledge / close").disabled).toBe(true);
    const rows = dialog.children.find((child) => child.tag === "ul")!.children;
    expect(rows[0]!.children[1]!.value).toBe(50);
    expect(rows[0]!.children[1]!.max).toBe(100);
    expect(rows[0]!.children[2]!.textContent).toContain("(50%)");
    expect(rows[1]!.children[1]!.value).toBeUndefined();
    job.tasks[0]!.state = "complete";
    await state.refresh();
    expect(button("Acknowledge / close").disabled).toBe(true);
    job.tasks[1]!.state = "complete";
    job.complete = true;
    await state.refresh();
    expect(dialog.open).toBe(true);
    expect(button("Acknowledge / close").disabled).toBe(false);
    await state.acknowledge();
    expect(dialog.open).toBe(false);
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await state.refresh();
    expect(dialog.open).toBe(false);
    modal.dispose();
  });

  it("restores mixed-success rows and retries only artifacts while preserving errors and destination", async () => {
    const { state, job, api, modal, dialog, button, stop } = fixture();
    job.complete = true;
    job.tasks[0]!.state = "complete";
    Object.assign(job.tasks[1]!, { state: "failed", error: "Download timed out", retryable: true });
    await state.refresh();
    expect(dialog.children[0]!.textContent).toBe("Saved with artifact errors");
    expect(dialog.children[2]!.textContent).toContain("experiments/run");
    const rows = dialog.children.find((child) => child.tag === "ul")!.children;
    expect(rows[1]!.children[0]!.textContent).toContain("Download timed out");
    button("Retry failed artifacts").dispatchEvent(new Event("click"));
    await Promise.resolve();
    expect(api.retryExperimentFinalization).toHaveBeenCalledWith("run");
    expect(stop).not.toHaveBeenCalled();
    expect(dialog.open).toBe(true);
    modal.dispose();
  });

  it("makes unsuccessful safety distinct from artifact failure and offers the original stop retry", () => {
    const { state, modal, dialog, button, stop, api } = fixture();
    state.begin();
    state.failSafety(new Error("Rotor still turning"));
    expect(dialog.children[0]!.textContent).toBe("Safety shutdown unsuccessful");
    expect(button("Retry safety shutdown").hidden).toBe(false);
    expect(button("Retry failed artifacts").hidden).toBe(true);
    button("Retry safety shutdown").dispatchEvent(new Event("click"));
    expect(stop).toHaveBeenCalledOnce();
    expect(api.retryExperimentFinalization).not.toHaveBeenCalled();
    modal.dispose();
  });

  it("offers save retry even when a lost request leaves the journal pending", async () => {
    const { state, job, modal, button } = fixture();
    job.tasks[0]!.id = "journal";
    job.tasks[0]!.state = "pending";
    state.begin();
    state.beginArtifacts(job.experiment_id);
    state.failArtifacts(new Error("Save request lost"));
    await state.refresh();
    expect(button("Retry failed artifacts").hidden).toBe(false);
    expect(button("Retry safety shutdown").hidden).toBe(true);
    expect(button("Acknowledge / close").disabled).toBe(true);
    modal.dispose();
  });

  it("offers one whole-job cancellation button, preserves safety, and shows cancelled bytes and retry", async () => {
    const { state, job, api, modal, dialog, button, stop } = fixture();
    job.tasks[1]!.cancellable = false;
    await state.refresh();
    let rows = dialog.children.find((child) => child.tag === "ul")!.children;
    expect(rows[1]!.children.some((child) => child.tag === "button")).toBe(false);
    expect(rows[0]!.children.some((child) => child.tag === "button")).toBe(false);
    const cancel = button("Cancel remaining tasks");
    expect(cancel.hidden).toBe(false);
    cancel.dispatchEvent(new Event("click"));
    await vi.waitFor(() => expect(state.busy).toBe(false));
    expect(api.cancelExperimentFinalization).toHaveBeenCalledExactlyOnceWith("run");
    expect(button("Cancellation requested").disabled).toBe(true);
    expect(stop).not.toHaveBeenCalled();
    Object.assign(job.tasks[0]!, { state: "cancelled", cancellable: false, retryable: true });
    job.tasks[1]!.state = "complete";
    job.complete = true;
    await state.refresh();
    rows = dialog.children.find((child) => child.tag === "ul")!.children;
    expect(rows[0]!.children[0]!.textContent).toContain("cancelled");
    expect(rows[0]!.children[0]!.textContent).toContain("50 bytes retained");
    expect(button("Retry failed artifacts").hidden).toBe(false);
    expect(button("Acknowledge / close").disabled).toBe(false);
    expect(button("Cancellation requested").hidden).toBe(true);
    modal.dispose();
  });
});
