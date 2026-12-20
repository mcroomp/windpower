import { describe, expect, it, vi } from "vitest";
import { LinkHubApi } from "../src/api";
import { ExperimentFinalizer } from "../src/experiment-finalization";
import type { ExperimentFinalization } from "../src/types";

function job(): ExperimentFinalization {
  return {
    experiment_id: "run/id", name: "Restored run", directory: "experiments/restored",
    acknowledged: false, complete: false, cancel_requested: false,
    tasks: [{ id: "phone:tripod", label: "Tripod", state: "running", phase: "Waiting for final chunk",
      received_bytes: 10, total_bytes: null, error: null, retryable: false, cancellable: true }],
  };
}

function fixture() {
  const saved = job();
  const api = {
    experimentFilesUrl: (id: string) => `/v1/experiment/${encodeURIComponent(id)}/files`,
    cancelExperimentFinalization: vi.fn(async () => {
      saved.cancel_requested = true;
      return structuredClone(saved);
    }),
    latestExperimentFinalization: vi.fn(async (): Promise<ExperimentFinalization | null> => structuredClone(saved)),
    experimentFinalization: vi.fn(async () => structuredClone(saved)),
    retryExperimentFinalization: vi.fn(async () => structuredClone(saved)),
    acknowledgeExperimentFinalization: vi.fn(async () => ({ ...saved, acknowledged: true })),
  };
  return { saved, api, state: new ExperimentFinalizer(api, vi.fn()) };
}

describe("server-owned experiment finalization", () => {
  it("resumes the latest unacknowledged job after reload and keeps its destination until acknowledgment", async () => {
    const { saved, api, state } = fixture();
    await state.refresh();
    expect(state.visible).toBe(true);
    expect(state.job?.directory).toBe("experiments/restored");
    expect(state.directoryUrl).toBe("/v1/experiment/run%2Fid/files");
    expect(state.safety).toBeNull();
    await state.acknowledge();
    expect(api.acknowledgeExperimentFinalization).not.toHaveBeenCalled();
    saved.tasks[0]!.state = "complete";
    saved.complete = true;
    await state.refresh();
    expect(api.experimentFinalization).toHaveBeenCalledWith(saved.experiment_id);
    expect(state.canAcknowledge).toBe(true);
    expect(state.visible).toBe(true);
    await state.acknowledge();
    expect(api.acknowledgeExperimentFinalization).toHaveBeenCalledWith(saved.experiment_id);
    expect(state.visible).toBe(false);
  });

  it("does not silently dismiss discovery or acknowledgement failures", async () => {
    const { api, saved, state } = fixture();
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await state.refresh();
    expect(state.visible).toBe(true);
    expect(state.error).toContain("offline");
    expect(state.canAcknowledge).toBe(false);
    saved.complete = true;
    saved.tasks[0]!.state = "failed";
    await state.refresh();
    api.acknowledgeExperimentFinalization.mockRejectedValueOnce(new Error("ack lost"));
    await state.acknowledge();
    expect(state.visible).toBe(true);
    expect(state.error).toContain("ack lost");
    await state.refresh();
    await state.acknowledge();
    expect(state.visible).toBe(false);
  });

  it("coalesces polls and never treats complete=true with pending tasks as terminal", async () => {
    const { saved, api, state } = fixture();
    saved.complete = true;
    await Promise.all([state.refresh(), state.refresh()]);
    expect(api.latestExperimentFinalization).toHaveBeenCalledOnce();
    expect(state.terminal).toBe(false);
    expect(state.canAcknowledge).toBe(false);
  });

  it("recovers a failed latest lookup when the server confirms there is no finalization", async () => {
    const { api, state } = fixture();
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline")).mockResolvedValue(null);
    await state.refresh();
    expect(state.visible).toBe(true);
    await state.refresh();
    expect(state.error).toBeNull();
    expect(state.visible).toBe(false);
  });

  it("keeps acknowledged finalization closed when the server goes offline, then discovers new work", async () => {
    const { api, saved, state } = fixture();
    saved.complete = true;
    saved.tasks[0]!.state = "complete";
    await state.refresh();
    await state.acknowledge();
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await state.refresh();
    expect(state.visible).toBe(false);
    expect(state.job).toBeNull();
    expect(state.error).toContain("offline");
    expect(state.error).not.toContain("artifact completion is unconfirmed");
    saved.experiment_id = "next-run";
    saved.complete = false;
    saved.tasks[0]!.state = "running";
    await state.refresh();
    expect(state.visible).toBe(true);
    expect(state.job?.experiment_id).toBe("next-run");
    expect(state.error).toBeNull();
  });

  it("keeps idle discovery failures non-modal after confirming no pending job", async () => {
    const { api, state } = fixture();
    api.latestExperimentFinalization.mockResolvedValueOnce(null);
    await state.refresh();
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await state.refresh();
    expect(state.visible).toBe(false);
    expect(state.error).toContain("offline");
  });

  it("keeps a known unfinished job visible when its status request fails", async () => {
    const { api, state } = fixture();
    await state.refresh();
    api.experimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await state.refresh();
    expect(state.visible).toBe(true);
    expect(state.job?.experiment_id).toBe("run/id");
    expect(state.error).toContain("artifact completion is unconfirmed");
    expect(state.canAcknowledge).toBe(false);
  });

  it("recovers an acknowledgment whose successful response was lost", async () => {
    const { api, saved, state } = fixture();
    saved.complete = true;
    saved.tasks[0]!.state = "complete";
    await state.refresh();
    api.acknowledgeExperimentFinalization.mockImplementationOnce(async () => {
      saved.acknowledged = true;
      throw new Error("Response lost");
    });
    await state.acknowledge();
    expect(state.visible).toBe(true);
    await state.refresh();
    expect(state.visible).toBe(false);
    expect(state.error).toBeNull();
    expect(state.artifactsStarted).toBe(false);
  });

  it("ignores a failed discovery request superseded by physical shutdown", async () => {
    const { api, state } = fixture();
    let reject!: (error: Error) => void;
    api.latestExperimentFinalization.mockReturnValueOnce(new Promise((_, failure) => { reject = failure; }));
    const discovery = state.refresh();
    state.begin();
    reject(new Error("Old request failed"));
    await discovery;
    expect(state.error).toBeNull();
    expect(state.safety).toBe("Stopping motor…");
    expect(state.visible).toBe(true);
    expect(state.job).toBeNull();
  });

  it("retains save retry eligibility when status still shows a pending journal", async () => {
    const { api, saved, state } = fixture();
    saved.tasks[0]!.id = "journal";
    saved.tasks[0]!.state = "pending";
    state.begin();
    state.beginArtifacts(saved.experiment_id);
    state.failArtifacts(new Error("Save request lost"));
    await state.refresh();
    expect(state.error).toBeNull();
    expect(state.saveUnconfirmed).toBe(true);
    expect(state.canAcknowledge).toBe(false);
    expect(state.canCancel).toBe(false);
    saved.tasks[0]!.state = "complete";
    saved.complete = true;
    await state.retry();
    expect(api.retryExperimentFinalization).toHaveBeenCalledWith(saved.experiment_id);
    expect(state.saveUnconfirmed).toBe(false);
    expect(state.canAcknowledge).toBe(true);
  });

  it("requires safety retry before cancellation, acknowledgment or artifact retry", async () => {
    const { api, state } = fixture();
    await state.refresh();
    state.failSafety(new Error("Shutdown interrupted"));
    expect(state.canCancel).toBe(false);
    expect(state.canAcknowledge).toBe(false);
    await state.cancel();
    await state.retry();
    await state.acknowledge();
    expect(api.cancelExperimentFinalization).not.toHaveBeenCalled();
    expect(api.retryExperimentFinalization).not.toHaveBeenCalled();
    expect(api.acknowledgeExperimentFinalization).not.toHaveBeenCalled();
  });

  it("requests whole-job cancellation during protected phases, polls races, and permits retry of retained bytes", async () => {
    const { api, saved, state } = fixture();
    saved.tasks.push({ ...saved.tasks[0]!, id: "gopro", label: "GoPro", phase: "Stopping shutter", cancellable: false });
    saved.tasks[0]!.cancellable = false;
    await state.cancel();
    expect(api.cancelExperimentFinalization).not.toHaveBeenCalled();
    await state.refresh();
    await state.cancel();
    expect(api.cancelExperimentFinalization).toHaveBeenCalledExactlyOnceWith(saved.experiment_id);
    await state.cancel();
    expect(api.cancelExperimentFinalization).toHaveBeenCalledOnce();
    expect(state.job?.tasks[0]?.state).toBe("running");
    expect(state.job?.cancel_requested).toBe(true);
    expect(state.terminal).toBe(false);
    Object.assign(saved.tasks[0]!, { state: "cancelled", retryable: true, cancellable: false });
    saved.tasks[1]!.state = "complete";
    saved.complete = true;
    await state.refresh();
    expect(state.canAcknowledge).toBe(true);
    expect(state.job?.tasks[0]).toMatchObject({ state: "cancelled", received_bytes: 10 });
    await state.retry();
    expect(api.retryExperimentFinalization).toHaveBeenCalledWith(saved.experiment_id);
  });

  it("restores persisted cancellation without allowing another cancel request", async () => {
    const { api, saved, state } = fixture();
    saved.cancel_requested = true;
    await state.refresh();
    expect(state.canCancel).toBe(false);
    await state.cancel();
    expect(api.cancelExperimentFinalization).not.toHaveBeenCalled();
    expect(state.terminal).toBe(false);
  });

  it("uses the agreed envelopes, encoded IDs and artifact-only HTTP actions", async () => {
    const saved = job();
    const transport = vi.fn(async (_input: RequestInfo | URL, _init?: RequestInit) => new Response(JSON.stringify({ finalization: saved })));
    const api = new LinkHubApi("", transport);
    expect(await api.latestExperimentFinalization()).toEqual(saved);
    expect(new LinkHubApi("https://linkhub.test:8999").experimentFilesUrl("a/b")).toBe("https://linkhub.test:8999/v1/experiment/a%2Fb/files");
    expect(await api.experimentFinalization(saved.experiment_id)).toEqual(saved);
    await api.retryExperimentFinalization(saved.experiment_id);
    await api.cancelExperimentFinalization(saved.experiment_id);
    await api.acknowledgeExperimentFinalization(saved.experiment_id);
    expect(transport.mock.calls.map((call) => call[0])).toEqual([
      "/v1/experiment/finalization", "/v1/experiment/run%2Fid/finalization",
      "/v1/experiment/run%2Fid/finalization/retry", "/v1/experiment/run%2Fid/finalization/cancel",
      "/v1/experiment/run%2Fid/finalization/acknowledge",
    ]);
    expect(transport.mock.calls[3]![1]).toMatchObject({ method: "POST", body: undefined });
  });
});
