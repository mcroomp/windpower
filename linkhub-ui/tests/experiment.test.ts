import { describe, expect, it, vi } from "vitest";

import { ExperimentController, formatElapsed } from "../src/experiment";
import { MavModeFlag } from "../src/generated/protocol";
import type { PassivePhase } from "../src/passive";
import type { CameraStatus, DiagnosticBatch, ExperimentFinalization, ExperimentInfo, LinkHubStatus, MessageRecord } from "../src/types";

const INFO: ExperimentInfo = {
  id: "e1", stopping: false, name: "Spin", description: "", run_id: "r1", started_at_ns: 0, start_cursor: "v1:1", directory: "x",
  telemetry_profile: "wifi",
  elapsed_ns: 0,
  clock_sync: { state: "synchronized", server: "ntp.test:123", offset_ns: 440_000_000, round_trip_ns: 20_000_000, stratum: 2, synchronized_at_ns: 0 },
  snapshot: {
    state: "complete", error: null, parameter_count: 900, completed_at_ns: 1,
    scripts: [{ name: "rawes.lua", bytes: 10, sha256: "ab" }],
  },
};

function withSnapshot(state: ExperimentInfo["snapshot"]["state"], error: string | null = null): ExperimentInfo {
  return { ...INFO, snapshot: { ...INFO.snapshot, state, error } };
}

function cameraStatus(devices: string[] = [], chunks = 0): CameraStatus {
  return {
    gopro: { enabled: false, model: null, state: "disabled", error: null },
    now_ns: Date.now() * 1e6,
    url: null, reason: null, qr_svg: null, experiment_id: INFO.id,
    phones: devices.map((stream) => ({
      stream, label: stream, recording: INFO.id, capture: null, last_seen_ns: Date.now() * 1e6,
    })),
    videos: devices.map((stream) => ({
      stream: `${stream}-abcd`, file: `video-${stream}-abcd.webm`,
      bytes: chunks * 1_000, chunks, updated_at_ns: Date.now() * 1e6, finished: false,
    })),
  };
}

function setup(rotorRpmAfterSleeps: number[]) {
  const calls: string[] = [];
  let clock = 0;
  let sleeps = 0;
  let active: ExperimentInfo | null = INFO;
  let listener: (record: MessageRecord) => void = () => undefined;
  const feedRpm = (value: number) => listener({
    message: "NAMED_VALUE_FLOAT", direction: "rx", system_id: 1, component_id: 1,
    cursor: "v1:2", received_time: "", received_time_ns: 0, fields: { name: "SIM_RPM", value },
  });
  const api = {
    experimentFilesUrl: (id: string) => `/v1/experiment/${encodeURIComponent(id)}/files`,
    cancelExperimentFinalization: vi.fn(),
    latestExperimentFinalization: vi.fn(async (): Promise<ExperimentFinalization | null> => null),
    experimentFinalization: vi.fn(async (): Promise<ExperimentFinalization> => ({
      experiment_id: INFO.id, name: INFO.name, directory: INFO.directory,
      tasks: [], complete: true, acknowledged: false, cancel_requested: false,
    })),
    retryExperimentFinalization: vi.fn(),
    acknowledgeExperimentFinalization: vi.fn(),
    experiment: vi.fn(async () => active),
    startExperiment: vi.fn(async () => { active = INFO; return active; }),
    cameraStatus: vi.fn(async (): Promise<CameraStatus> => cameraStatus()),
    onboardLogEvents: vi.fn(async (after: string): Promise<DiagnosticBatch> => ({ records: [], next_cursor: after })),
    stopExperiment: vi.fn(async () => {
      calls.push("save");
      const experiment = active!;
      active = null;
      return { experiment, stopped_at_ns: 1, end_cursor: "v1:9", record_count: 5, path: "x/mavlog.json" };
    }),
    prepareExperimentStop: vi.fn(async (_id: string) => {
      calls.push("prepare-stop");
      active = { ...active!, stopping: true };
      return active;
    }),
    status: vi.fn(async () => ({ base_mode: MavModeFlag.SAFETY_ARMED }) as LinkHubStatus),
    markExperiment: vi.fn(async (label: string) => ({ label, cursor: "v1:5", elapsed_s: 75 })),
  };
  const passive = {
    phase: "running" as PassivePhase,
    stop: vi.fn(async () => { calls.push("safe-off"); }),
  };
  const write = vi.fn();
  const controller = new ExperimentController(
    api,
    { profile: "wifi", onRecord: (next) => { listener = next; return () => undefined; } },
    passive,
    write,
    {
      pollMs: 100,
      spinDownTimeoutMs: 1_000,
      recordingTimeoutMs: 1_000,
      now: () => clock,
      sleep: async (ms) => {
        clock += ms;
        const rpm = rotorRpmAfterSleeps[sleeps++];
        if (rpm !== undefined) feedRpm(rpm);
      },
    },
  );
  return { api, passive, controller, calls, feedRpm, write, advance: (ms: number) => { clock += ms; } };
}

describe("experiment controller", () => {
  it("serializes startup before discovery and refuses concurrent start or stop", async () => {
    const { api, controller } = setup([]);
    let resolve!: (value: null) => void;
    api.latestExperimentFinalization.mockReturnValueOnce(new Promise((done) => { resolve = done; }));
    const starting = controller.start("Spin", "");
    await expect(controller.start("Duplicate", "")).rejects.toThrow("already active or starting");
    await expect(controller.stop()).rejects.toThrow("still starting");
    expect(api.startExperiment).not.toHaveBeenCalled();
    expect(api.prepareExperimentStop).not.toHaveBeenCalled();
    resolve(null);
    await starting;
    expect(api.startExperiment).toHaveBeenCalledOnce();
  });

  it("refuses startup when idle finalization status cannot be verified", async () => {
    const { api, controller } = setup([]);
    await controller.finalization.refresh();
    api.latestExperimentFinalization.mockRejectedValueOnce(new Error("offline"));
    await expect(controller.start("Spin", "")).rejects.toThrow("offline");
    expect(api.startExperiment).not.toHaveBeenCalled();
    expect(controller.stage).toBe("idle");
  });

  it("does not return the old saved run while a new startup is checking finalization", async () => {
    const { api, controller } = setup([]);
    await controller.stop();
    api.acknowledgeExperimentFinalization.mockResolvedValue({
      ...controller.finalization.job!, acknowledged: true,
    });
    await controller.finalization.acknowledge();
    let resolve!: (value: null) => void;
    api.latestExperimentFinalization.mockReturnValueOnce(new Promise((done) => { resolve = done; }));
    const starting = controller.start("Next", "");
    await expect(controller.stop()).rejects.toThrow("still starting");
    resolve(null);
    await starting;
    expect(api.stopExperiment).toHaveBeenCalledOnce();
  });

  it("locks cached readiness after a failed experiment poll and recovers on a fresh response", async () => {
    const { api, controller } = setup([]);
    await controller.refresh();
    expect(controller.controlsReady).toBe(true);
    api.experiment.mockRejectedValueOnce(new Error("offline"));
    await expect(controller.refresh()).rejects.toThrow("offline");
    expect(controller.controlsReady).toBe(false);
    await controller.refresh();
    expect(controller.controlsReady).toBe(true);
  });

  it("can resume physical shutdown after discovering its pending job on reload", async () => {
    const { api, controller, calls } = setup([]);
    api.experiment.mockResolvedValue({ ...INFO, stopping: true });
    api.latestExperimentFinalization.mockResolvedValue({
      experiment_id: INFO.id, name: INFO.name, directory: INFO.directory,
      complete: false, acknowledged: false, cancel_requested: false,
      tasks: [{ id: "journal", label: "Journal", state: "pending", phase: "Waiting",
        received_bytes: 0, total_bytes: null, error: null, retryable: true, cancellable: false }],
    });
    await controller.finalization.refresh();
    await controller.refresh();
    expect(controller.stage).toBe("stop-failed");
    expect(controller.finalization.safetyError).toContain("interrupted");
    expect(controller.finalization.canAcknowledge).toBe(false);
    await controller.stop();
    expect(calls).toEqual(["prepare-stop", "safe-off", "save"]);
    expect(controller.finalization.safetyError).toBeNull();
  });

  it("does not reuse the previous stop result for a newly discovered experiment", async () => {
    const { api, controller } = setup([]);
    await controller.stop();
    api.acknowledgeExperimentFinalization.mockResolvedValue({
      ...controller.finalization.job!, acknowledged: true,
    });
    await controller.finalization.acknowledge();
    const next = { ...INFO, id: "e2" };
    api.experiment.mockResolvedValue(next);
    api.prepareExperimentStop.mockResolvedValue({ ...next, stopping: true });
    api.stopExperiment.mockResolvedValue({
      experiment: next, stopped_at_ns: 2, end_cursor: "v1:20", record_count: 7, path: "next/mavlog.json",
    });
    await controller.refresh();
    const saved = await controller.stop();
    expect(saved.experiment.id).toBe("e2");
    expect(api.prepareExperimentStop).toHaveBeenLastCalledWith("e2");
    expect(api.stopExperiment).toHaveBeenCalledTimes(2);
    expect(api.stopExperiment).toHaveBeenLastCalledWith("e2");
  });

  it("opens immediately, preserves shutdown order, and waits for delayed phone and log artifacts", async () => {
    const { controller, api, calls } = setup([]);
    const job: ExperimentFinalization = {
      experiment_id: INFO.id, name: INFO.name, directory: INFO.directory,
      complete: false, acknowledged: false, cancel_requested: false,
      tasks: ["journal", "phone:tripod", "gopro", "onboard_logs"].map((id) => ({
        id, label: id, state: id === "journal" ? "complete" : id === "gopro" ? "skipped" : "running",
        phase: "finalizing", received_bytes: 50, total_bytes: 100, error: null, retryable: false, cancellable: false,
      })),
    };
    api.experimentFinalization.mockResolvedValue(job);
    const stopping = controller.stop();
    expect(controller.finalization.visible).toBe(true);
    expect(controller.finalization.safety).toContain("Stopping motor");
    await stopping;
    expect(calls).toEqual(["prepare-stop", "safe-off", "save"]);
    expect(controller.finalization.canAcknowledge).toBe(false);
    await expect(controller.start("Too early", "")).rejects.toThrow("Acknowledge");
    job.tasks[1]!.state = "complete";
    await controller.finalization.refresh();
    expect(controller.finalization.terminal).toBe(false);
    job.tasks[3]!.state = "complete";
    job.complete = true;
    await controller.finalization.refresh();
    expect(controller.finalization.canAcknowledge).toBe(true);
    expect(controller.finalization.visible).toBe(true);
    await controller.stop();
    expect(calls).toEqual(["prepare-stop", "safe-off", "save"]);
  });

  it("keeps artifact status failure explicit and retries artifacts without repeating physical shutdown", async () => {
    const { controller, api, calls } = setup([]);
    api.experimentFinalization.mockRejectedValueOnce(new Error("network down"));
    await controller.stop();
    expect(controller.finalization.error).toContain("network down");
    expect(controller.finalization.safetyError).toBeNull();
    expect(controller.finalization.visible).toBe(true);
    expect(controller.finalization.canAcknowledge).toBe(false);
    const job: ExperimentFinalization = {
      experiment_id: INFO.id, name: INFO.name, directory: "saved/run",
      complete: true, acknowledged: false, cancel_requested: false,
      tasks: [{ id: "gopro", label: "GoPro", state: "failed", phase: "transfer",
        received_bytes: 10, total_bytes: null, error: "Camera unavailable", retryable: true, cancellable: false }],
    };
    api.experimentFinalization.mockResolvedValue(job);
    await controller.finalization.refresh();
    expect(controller.finalization.error).toBeNull();
    expect(controller.finalization.terminal).toBe(true);
    api.retryExperimentFinalization.mockResolvedValue({ ...job, complete: false });
    await controller.finalization.retry();
    expect(api.retryExperimentFinalization).toHaveBeenCalledExactlyOnceWith(INFO.id);
    expect(controller.finalization.canAcknowledge).toBe(false);
    expect(calls).toEqual(["prepare-stop", "safe-off", "save"]);
  });

  it("distinguishes an unsuccessful save response from an unsuccessful safety shutdown", async () => {
    const { controller, api, calls } = setup([]);
    api.stopExperiment.mockRejectedValueOnce(new Error("Save response lost"));
    api.experimentFinalization.mockResolvedValue({
      experiment_id: INFO.id, name: INFO.name, directory: INFO.directory,
      complete: true, acknowledged: false, cancel_requested: false,
      tasks: [{ id: "journal", label: "Journal", state: "failed", phase: "save",
        received_bytes: 0, total_bytes: null, error: "Disk unavailable", retryable: true, cancellable: false }],
    });
    await expect(controller.stop()).rejects.toThrow("Save response lost");
    expect(controller.finalization.safetyError).toBeNull();
    expect(api.experimentFinalization).toHaveBeenCalledWith(INFO.id);
    expect(controller.finalization.job?.tasks[0]?.error).toBe("Disk unavailable");
    await expect(controller.stop()).rejects.toThrow("retry artifacts");
    await controller.finalization.refresh();
    expect(calls).toEqual(["prepare-stop", "safe-off"]);
  });

  it.each(["starting", "idle", "failed", "disabled"] as const)("requires enabled GoPro recording rather than %s", async (state) => {
    const { controller, api, advance } = setup([]);
    const camera = cameraStatus();
    camera.gopro = { enabled: true, model: "hero3", state, error: state === "failed" ? "SD full" : null };
    api.cameraStatus.mockResolvedValue(camera);
    await controller.refresh();
    advance(1000);
    await expect(controller.requireActive("arm")).rejects.toThrow("GoPro");
    expect(controller.videoCheck.detail).not.toContain("No cameras");
    expect(controller.controlsReady).toBe(false);
    camera.gopro.state = "recording";
    camera.gopro.error = null;
    await controller.requireActive("arm");
    expect(controller.videoCheck.detail).toBe("Recordings verified");
    camera.gopro.enabled = false;
    camera.gopro.state = "disabled";
    await expect(controller.requireActive("arm")).rejects.toThrow("GoPro");
  });

  it("reports onboard download start and completion after saving, ignoring other experiments", async () => {
    const { controller, api, write } = setup([]);
    await controller.stop();
    expect(controller.active).toBeNull();
    expect(write).toHaveBeenCalledWith(expect.stringContaining("Checking for new onboard logs (.BIN)"));
    const event = (sequence: number, experiment_id: string, state: string) => ({
      cursor: `v1:${sequence}`,
      data: {
        source: "linkhub", event: "experiment.onboard_logs",
        fields: { experiment_id, onboard_logs: {
          state, id: 5, percent: 50, received_bytes: 500, total_bytes: 1000,
          logs: [{ file: "onboard-5.BIN" }],
        } },
      },
    });
    api.onboardLogEvents.mockResolvedValueOnce({
      records: [event(10, "other", "complete"), event(11, INFO.id, "downloading")], next_cursor: "v1:11",
    }).mockResolvedValueOnce({
      records: [event(12, INFO.id, "progress"), event(13, INFO.id, "complete")], next_cursor: "v1:13",
    });
    await controller.refreshOnboardLogs();
    expect(api.onboardLogEvents).toHaveBeenNthCalledWith(1, "v1:9");
    expect(write).toHaveBeenCalledWith("Spin: Downloading onboard logs (.BIN)…", "info");
    await controller.refreshOnboardLogs();
    expect(api.onboardLogEvents).toHaveBeenNthCalledWith(2, "v1:11");
    expect(write).toHaveBeenCalledWith(`Spin: Downloading onboard-5.BIN: 50% (500 / ${(1000).toLocaleString()} bytes)`, "info");
    expect(write).toHaveBeenCalledWith("Spin: Onboard log downloads complete (1 .BIN file)", "info");
    expect(write).not.toHaveBeenCalledWith(expect.stringContaining("complete"), "error");
    await controller.refreshOnboardLogs();
    expect(api.onboardLogEvents).toHaveBeenCalledTimes(2);
  });

  it("ramps the motor down, waits for the rotor to stop, then safe-offs and saves", async () => {
    const { controller, calls, feedRpm } = setup([90, 90, 40, 0.5]);
    await controller.refresh();
    feedRpm(120);
    const saved = await controller.stop();
    expect(saved.record_count).toBe(5);
    expect(calls).toEqual(["prepare-stop", "safe-off", "save"]);
    expect(controller.active).toBeNull();
    expect(controller.stage).toBe("idle");
  });

  it("does not disarm or end the experiment while the rotor keeps turning", async () => {
    const { controller, api, passive, feedRpm } = setup(Array(20).fill(50));
    await controller.refresh();
    feedRpm(50);
    await expect(controller.stop()).rejects.toThrow("Rotor still turning");
    expect(controller.finalization.safetyError).toContain("Rotor still turning");
    expect(controller.finalization.artifactsStarted).toBe(false);
    expect(passive.stop).not.toHaveBeenCalled();
    expect(api.stopExperiment).not.toHaveBeenCalled();
    expect(controller.running).toBe(false);
    expect(controller.stage).toBe("stop-failed");
    await controller.refresh();
    expect(controller.controlsReady).toBe(false);
    await expect(controller.requireActive("Motor start")).rejects.toThrow("start an experiment first");
    feedRpm(0);
    await controller.stop();
    expect(controller.finalization.safetyError).toBeNull();
    expect(api.stopExperiment).toHaveBeenCalledWith(INFO.id);
    expect(controller.stage).toBe("idle");
  });

  it("restores a server shutdown latch after reload without allowing motor starts", async () => {
    const { controller, api } = setup([]);
    api.experiment.mockResolvedValue({ ...INFO, stopping: true });
    await controller.refresh();
    expect(controller.running).toBe(false);
    expect(controller.stage).toBe("stop-failed");
    expect(controller.motorLeaseExperimentId).toBeNull();
    await expect(controller.requireActive("Motor start")).rejects.toThrow("refused");
    await controller.stop();
    expect(api.prepareExperimentStop).toHaveBeenCalledWith(INFO.id);
    expect(api.stopExperiment).toHaveBeenCalledWith(INFO.id);
  });

  it("keeps a failed server motor stop locked and does not disarm or save", async () => {
    const { controller, api, passive } = setup([]);
    api.prepareExperimentStop.mockImplementation(async () => {
      api.experiment.mockResolvedValue({ ...INFO, stopping: true });
      throw new Error("Bluetooth motor state is unconfirmed");
    });
    await controller.refresh();
    await expect(controller.stop()).rejects.toThrow("unconfirmed");
    expect(controller.running).toBe(false);
    expect(controller.stage).toBe("stop-failed");
    expect(passive.stop).not.toHaveBeenCalled();
    expect(api.stopExperiment).not.toHaveBeenCalled();
  });

  it("saves without hardware commands when no motor or vehicle has connected", async () => {
    const { controller, api, passive, calls } = setup([]);
    passive.phase = "idle";
    api.status.mockResolvedValue({
      connected: false, ready: false, base_mode: "", received_messages: 0,
    } as LinkHubStatus);
    await controller.refresh();

    await controller.stop();

    expect(api.prepareExperimentStop).toHaveBeenCalledWith(INFO.id);
    expect(passive.stop).not.toHaveBeenCalled();
    expect(calls).toEqual(["prepare-stop", "save"]);
    expect(controller.active).toBeNull();
    expect(controller.stage).toBe("idle");
  });

  it("refuses gated actions without an active experiment", async () => {
    const { controller, api } = setup([]);
    api.experiment.mockResolvedValue(null);
    await expect(controller.requireActive("arm")).rejects.toThrow("arm refused: start an experiment first");
  });

  it("allows starting without cameras and reports that no video is being recorded", async () => {
    const { api, controller, write } = setup([]);
    await controller.start("Spin", "");
    expect(api.startExperiment).toHaveBeenCalledExactlyOnceWith("Spin", "", "wifi");
    expect(controller.running).toBe(true);
    await controller.refresh();
    expect(controller.videoCheck).toEqual({ state: "ready", detail: "No cameras connected" });
    expect(write).toHaveBeenCalledWith(expect.stringContaining("Experiment started: Spin"));
  });

  it("keeps actions locked until every phone has at least two saved chunks", async () => {
    const { api, controller } = setup([]);
    api.cameraStatus
      .mockResolvedValueOnce(cameraStatus(["one", "two"]))
      .mockResolvedValueOnce(cameraStatus(["one", "two"], 1))
      .mockResolvedValueOnce({
        ...cameraStatus(["one", "two"], 2),
        videos: cameraStatus(["one"], 2).videos,
      })
      .mockResolvedValue(cameraStatus(["one", "two"], 2));
    await controller.start("Spin", "");
    expect(controller.running).toBe(true);
    await controller.refresh();
    expect(controller.controlsReady).toBe(false);
    await expect(controller.requireActive("arm")).rejects.toThrow("two");
    await expect(controller.requireActive("arm")).resolves.toBeUndefined();
    expect(controller.controlsReady).toBe(true);
  });

  it("times out on heartbeat-only recording claims, keeps actions locked, and can still stop", async () => {
    const { api, controller, advance } = setup([]);
    api.cameraStatus.mockResolvedValue(cameraStatus(["one"]));
    await controller.start("Spin", "");
    await controller.refresh();
    expect(controller.videoCheck.state).toBe("pending");
    advance(1_000);
    await controller.refresh();
    expect(controller.active).toEqual(INFO);
    expect(controller.videoCheck).toMatchObject({ state: "failed", detail: expect.stringContaining("one") });
    expect(controller.running).toBe(true);
    await expect(controller.requireActive("Motor turn on")).rejects.toThrow("Motor turn on refused: one");
    await controller.stop();
    expect(api.stopExperiment).toHaveBeenCalledOnce();
    expect(controller.stage).toBe("idle");
  });

  it("does not mistake a disconnected expected phone for a camera-free experiment", async () => {
    const { api, controller } = setup([]);
    api.cameraStatus
      .mockResolvedValueOnce(cameraStatus(["one"]))
      .mockResolvedValue(cameraStatus());
    await controller.start("Spin", "");
    await expect(controller.requireActive("arm")).rejects.toThrow("one: disconnected");
  });

  it.each(["stale", "finished", "empty", "wrong-phone", "wrong-experiment"] as const)(
    "rejects %s video even when the phone claims it is recording",
    async (problem) => {
      const { api, controller } = setup([]);
      const camera = cameraStatus(["one"], 2);
      const video = camera.videos[0]!;
      if (problem === "stale") video.updated_at_ns = (Date.now() - 11_000) * 1e6;
      if (problem === "finished") video.finished = true;
      if (problem === "empty") video.bytes = 0;
      if (problem === "wrong-phone") video.stream = "someone-else-abcd";
      if (problem === "wrong-experiment") camera.experiment_id = "old";
      api.cameraStatus.mockResolvedValue(camera);
      await expect(controller.requireActive("arm")).rejects.toThrow("arm refused:");
      expect(controller.controlsReady).toBe(false);
    },
  );

  it("rechecks recording after reload, locks on a stall, and recovers when data resumes", async () => {
    const { api, controller } = setup([]);
    api.cameraStatus.mockResolvedValue(cameraStatus(["one"], 2));
    await controller.refresh();
    expect(controller.running).toBe(true);
    const stalled = cameraStatus(["one"], 2);
    stalled.videos[0]!.updated_at_ns = (Date.now() - 11_000) * 1e6;
    api.cameraStatus.mockResolvedValue(stalled);
    await controller.refresh();
    expect(controller.videoCheck.state).toBe("failed");
    expect(controller.motorLeaseExperimentId).toBe(INFO.id);
    await expect(controller.requireActive("arm")).rejects.toThrow("arm refused:");
    api.cameraStatus.mockResolvedValue(cameraStatus(["one"], 3));
    await controller.refresh();
    expect(controller.controlsReady).toBe(true);
  });

  it("fails closed when camera status cannot be checked", async () => {
    const { api, controller } = setup([]);
    await controller.refresh();
    api.cameraStatus.mockRejectedValue(new Error("network down"));
    await expect(controller.requireActive("arm")).rejects.toThrow("network down");
    expect(controller.running).toBe(true);
    expect(controller.controlsReady).toBe(false);
  });

  it("starts even if camera status is unavailable", async () => {
    const { api, controller } = setup([]);
    api.cameraStatus.mockRejectedValueOnce(new Error("network down"));
    await expect(controller.start("Spin", "")).resolves.toEqual(INFO);
    await controller.refresh();
    expect(api.startExperiment).toHaveBeenCalledOnce();
    expect(controller.videoCheck).toMatchObject({ state: "failed", detail: expect.stringContaining("network down") });
    await expect(controller.requireActive("arm")).rejects.toThrow("Initial camera check unavailable");
  });

  it("keeps actions locked until the parameter and script snapshot is saved", async () => {
    const { api, controller } = setup([]);
    api.startExperiment.mockResolvedValue(withSnapshot("capturing"));
    api.experiment.mockResolvedValue(withSnapshot("capturing"));
    await controller.start("Spin", "");
    expect(controller.running).toBe(true);
    await expect(controller.requireActive("arm")).rejects.toThrow("capturing parameter and script snapshot");
    api.experiment.mockResolvedValue(INFO);
    await expect(controller.requireActive("arm")).resolves.toBeUndefined();
    expect(controller.active?.snapshot.state).toBe("complete");
  });

  it("records and stops on failed NTP sync but locks arm and motor actions", async () => {
    const { api, controller, write } = setup([]);
    const failed: ExperimentInfo = { ...INFO, clock_sync: { state: "failed", error: "NTP query timed out" } };
    api.startExperiment.mockResolvedValue(failed);
    api.experiment.mockResolvedValue(failed);
    await controller.start("Spin", "");
    await controller.refresh();
    expect(controller.running).toBe(true);
    expect(controller.controlsReady).toBe(false);
    expect(controller.motorLeaseExperimentId).toBeNull();
    await expect(controller.requireActive("arm")).rejects.toThrow("NTP query timed out");
    await expect(controller.requireActive("motor start")).rejects.toThrow("NTP synchronization failed");
    await controller.mark("clock unavailable");
    await controller.refresh();
    expect(write.mock.calls.filter(([text]) => String(text).includes("NTP synchronization failed"))).toHaveLength(1);
    await controller.stop();
    expect(api.stopExperiment).toHaveBeenCalledOnce();
  });

  it("does not apply an accuracy threshold to a successful NTP exchange", async () => {
    const { api, controller } = setup([]);
    api.experiment.mockResolvedValue({
      ...INFO,
      clock_sync: { ...INFO.clock_sync, state: "synchronized", server: "ntp.test:123",
        offset_ns: 60_000_000_000, round_trip_ns: 2_000_000_000, stratum: 15, synchronized_at_ns: 0 },
    });
    await controller.refresh();
    await expect(controller.requireActive("arm")).resolves.toBeUndefined();
    expect(controller.controlsReady).toBe(true);
    expect(controller.motorLeaseExperimentId).toBe(INFO.id);
  });

  it("uses server elapsed time plus a monotonic timer, not the browser wall clock", async () => {
    const { api, controller, advance } = setup([]);
    api.experiment.mockResolvedValue({ ...INFO, started_at_ns: 99_000_000_000, elapsed_ns: 10_000_000_000 });
    await controller.refresh();
    expect(controller.elapsedMilliseconds).toBe(10_000);
    advance(3_000);
    expect(controller.elapsedMilliseconds).toBe(13_000);
  });

  it("checks video freshness against LinkHub time when the browser clock is wrong", async () => {
    const { api, controller } = setup([]);
    const camera = cameraStatus(["phone"], 2);
    camera.now_ns += 60_000_000_000;
    camera.videos[0]!.updated_at_ns = camera.now_ns;
    api.cameraStatus.mockResolvedValue(camera);
    await controller.refresh();
    await expect(controller.requireActive("arm")).resolves.toBeUndefined();
    camera.videos[0]!.updated_at_ns -= 11_000_000_000;
    await expect(controller.requireActive("arm")).rejects.toThrow("waiting for live video saved to disk");
    expect(controller.controlsReady).toBe(false);
  });

  it("refuses to run when the snapshot fails and can still stop", async () => {
    const { api, controller } = setup([]);
    api.experiment.mockResolvedValue(withSnapshot("failed", "download @PARAM/param.pck: timeout"));
    await controller.start("Spin", "");
    await expect(controller.requireActive("arm")).rejects.toThrow("arm refused: parameter and script snapshot failed");
    expect(controller.running).toBe(true);
    expect(controller.active?.snapshot.error).toContain("timeout");
    await controller.stop();
    expect(api.stopExperiment).toHaveBeenCalledOnce();
  });

  it("starts and stops without waiting on video or a pending snapshot", async () => {
    const { api, controller, write } = setup([]);
    let resolveCamera!: (status: CameraStatus) => void;
    const pendingCamera = new Promise<CameraStatus>((resolve) => { resolveCamera = resolve; });
    api.cameraStatus.mockReturnValue(pendingCamera);
    api.startExperiment.mockResolvedValue(withSnapshot("capturing"));
    api.experiment.mockResolvedValueOnce(withSnapshot("capturing"));
    await expect(controller.start("Spin", "")).resolves.toEqual(withSnapshot("capturing"));
    expect(write).toHaveBeenCalledWith("Downloading parameters and scripts…");
    expect(write).toHaveBeenCalledWith(expect.stringContaining("Waiting for cameras:"));
    expect(controller.running).toBe(true);
    expect(controller.controlsReady).toBe(false);
    await controller.mark("before checks");
    expect(api.markExperiment).toHaveBeenCalledExactlyOnceWith("before checks");
    const pendingStatus = controller.refresh();
    const stop = controller.stop();
    expect(controller.running).toBe(false);
    await stop;
    resolveCamera(cameraStatus(["one"], 2));
    await pendingStatus;
    expect(controller.active).toBeNull();
    expect(controller.stage).toBe("idle");
  });

  it("marks segments only in an active experiment and reports the elapsed time", async () => {
    const { api, controller, write } = setup([]);
    await expect(controller.mark("high")).rejects.toThrow("start an experiment first");
    expect(api.markExperiment).not.toHaveBeenCalled();
    await controller.refresh();
    await controller.mark("collective high");
    expect(api.markExperiment).toHaveBeenCalledExactlyOnceWith("collective high");
    expect(write).toHaveBeenCalledWith("Mark at 01:15: collective high");
  });

  it("formats elapsed time for the stop button", () => {
    expect(formatElapsed(65_400)).toBe("01:05");
    expect(formatElapsed(3_725_000)).toBe("1:02:05");
  });
});
