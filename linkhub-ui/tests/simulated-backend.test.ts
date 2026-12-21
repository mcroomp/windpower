import { afterEach, describe, expect, it, vi } from "vitest";
import { LinkHubApi, LinkHubGenerationChanged } from "../src/api";
import { eulerFromAttitudeQuaternion } from "../src/attitude";
import { diagValue } from "../src/diag-array";
import { SimulatedBackend } from "../src/demo/simulated-backend";
import { ExperimentController } from "../src/experiment";
import { MavCmd, MavResult } from "../src/generated/protocol";
import { enumIs, isArmed } from "../src/mav";
import { PassiveController, parseRunPassive } from "../src/passive";
import { BLADE_PITCH_PARAMETERS } from "../src/swashplate";
import { TelemetryStore } from "../src/telemetry";
import { VehicleMotion } from "../src/vehicle-motion";
import { WobbleModel } from "../src/wobble-model";
import { YawModel } from "../src/yaw-model";

afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

function fixture() {
  let time = 0;
  const backend = new SimulatedBackend(() => time);
  return { api: new LinkHubApi("", backend.fetch), advance: (ms: number) => { time += ms; } };
}

async function drive<T>(operation: Promise<T>, timeoutMs = 25_000): Promise<T> {
  let done = false;
  void operation.then(() => { done = true; }, () => { done = true; });
  for (let time = 0; time < timeoutMs && !done; time += 50) await vi.advanceTimersByTimeAsync(50);
  if (!done) throw new Error("Browser experiment did not complete within its expected time");
  return operation;
}

describe("interactive browser simulator", () => {
  it("shows a sample camera QR without offering a real pairing URL or claiming a phone is connected", async () => {
    const { api } = fixture();
    const camera = await api.cameraStatus();
    expect(camera.qr_svg).toContain("<svg");
    expect(camera.reason).toContain("Demo only");
    expect(camera).toMatchObject({ url: null, phones: [], videos: [], experiment_id: null });
    await api.startExperiment("Camera example", "", "wifi");
    const activeCamera = await api.cameraStatus();
    expect(activeCamera.experiment_id).toBe((await api.experiment())!.id);
    expect(activeCamera.phones).toEqual([]);
    expect(activeCamera.videos).toEqual([]);
  });

  it("runs a complete experiment through unmodified production controllers without network or persistence", async () => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "setInterval", "clearInterval", "Date", "performance"] });
    const network = vi.fn(() => { throw new Error("Unexpected network access"); });
    vi.stubGlobal("fetch", network);
    const api = new LinkHubApi("", new SimulatedBackend().fetch);
    const telemetry = new TelemetryStore(api);
    const writes: string[] = [];
    const write = (value: string) => writes.push(value);
    const passive = new PassiveController(api, telemetry, write, () => undefined);
    const experiment = new ExperimentController(api, telemetry, passive, write);
    const stages: string[] = [];
    experiment.onChange(() => stages.push(experiment.stage));
    try {
      await telemetry.start();
      expect(isArmed(await api.status())).toBe(false);
      await experiment.start("Browser bench", "No files");
      await expect(experiment.requireActive("arm")).rejects.toThrow("capturing");
      await vi.advanceTimersByTimeAsync(1000);
      await experiment.refresh();
      expect(experiment.controlsReady).toBe(true);

      await drive(passive.start(parseRunPassive([])));
      expect(passive.phase).toBe("running");
      expect(isArmed(await api.status())).toBe(true);
      expect((await api.status()).custom_mode).toBe(20);

      const motor = await api.motorStatus();
      expect(motor).toMatchObject({ connected: true, running: false });
      if (!motor.available || !motor.control_id) throw new Error("Missing simulated motor connection");
      const motorControlId = motor.control_id;
      const runWithMotor = async (milliseconds: number) => {
        for (let elapsed = 0; elapsed < milliseconds; elapsed += 500) {
          await api.runMotor("demo-motor", motorControlId, 40, "forward", 2000, experiment.active!.id);
          await vi.advanceTimersByTimeAsync(Math.min(500, milliseconds - elapsed));
        }
      };
      await runWithMotor(5000);
      await passive.adjust("roll", 1);
      await passive.adjust("pitch", -1);
      await passive.adjust("yaw", 1);
      await passive.adjust("collective", 1);
      await runWithMotor(4000);
      const attitude = eulerFromAttitudeQuaternion(telemetry.get("ATTITUDE_QUATERNION"));
      expect(Math.abs(attitude!.roll)).toBeLessThanOrEqual(0.004);
      expect(Math.abs(attitude!.pitch)).toBeLessThanOrEqual(0.004);
      const diag = telemetry.get("DEBUG_FLOAT_ARRAY", "rx", "RAWES_DIAG")!;
      expect(diagValue(diag, "OL_RSP")).toBeGreaterThan(0.2);
      expect(diagValue(diag, "OL_PSP")).toBeLessThan(-0.3);
      const servos = telemetry.get("SERVO_OUTPUT_RAW")!.fields;
      const servo1 = Number(servos.servo1_raw);
      const servo2 = Number(servos.servo2_raw);
      const servo3 = Number(servos.servo3_raw);
      expect(Math.abs(servo1 - servo2)).toBeGreaterThan(10);
      expect(Math.abs((servo1 + servo2) / 2 - servo3)).toBeGreaterThan(10);
      expect(attitude?.yaw).toBeGreaterThan(0.03);
      expect(telemetry.get("ATTITUDE_TARGET")?.fields.thrust).toBeCloseTo(0.392, 3);
      const rpm = Number(telemetry.get("RPM")?.fields.rpm1);
      expect(rpm).toBeGreaterThan(800);
      await experiment.mark("Powered run");
      expect(writes.some((value) => value.includes("Powered run"))).toBe(true);
      await drive(experiment.stop());
      expect(stages).toEqual(expect.arrayContaining(["stopping-motor", "spin-down", "disarming", "saving", "idle"]));
      expect(isArmed(await api.status())).toBe(false);
      expect((await api.status()).custom_mode).toBe(1);
      for (const [name, value] of [["RAWES_MODE", 0], ["H_FLYBAR_MODE", 1], ["H_SV_MAN", 0], ["H_YAW_TRIM", 0], ["SERVO9_FUNCTION", 36]] as const) {
        expect((await api.getParameter(name)).value).toBe(value);
      }
      expect(Number(telemetry.get("RPM")?.fields.rpm1)).toBeLessThanOrEqual(10);
      expect(writes.some((value) => value.includes("No experiment data saved"))).toBe(true);
      expect(writes.some((value) => value.includes("RPM unavailable"))).toBe(false);
      expect(writes.some((value) => value.includes("onboard logs"))).toBe(false);
      expect(await api.experiment()).toBeNull();
      const finalization = await api.latestExperimentFinalization();
      expect(finalization).toMatchObject({ complete: true, acknowledged: false });
      expect(finalization!.directory).toContain("no experiment data saved");
      expect(finalization!.tasks.map(({ state }) => state)).toEqual(["complete", "skipped", "skipped", "skipped"]);
      expect(experiment.finalization.directoryUrl).toBeNull();
      expect((await api.cancelExperimentFinalization(finalization!.experiment_id)).tasks).toEqual(finalization!.tasks);
      await experiment.finalization.acknowledge();
      expect(await api.latestExperimentFinalization()).toBeNull();
      expect(network).not.toHaveBeenCalled();
    } finally {
      telemetry.stop();
    }
  });

  it("enforces checks, motor leases, ramp-down and spin-down even after a suspended tab", async () => {
    const { api, advance } = fixture();
    await expect(api.setArmed(true)).rejects.toThrow("Start an experiment");
    const motor = await api.motorStatus();
    if (!motor.available || !motor.control_id) throw new Error("Missing simulated motor connection");
    await expect(api.runMotor("demo-motor", motor.control_id, 40, "forward", 2000, "none")).rejects.toThrow("Start an experiment");
    const active = await api.startExperiment("Lease", "", "wifi");
    await expect(api.setArmed(true)).rejects.toThrow("captured");
    advance(1000);
    await expect(api.runMotor("demo-motor", "old-connection", 40, "forward", 2000, active.id)).rejects.toThrow("control session changed");
    await api.runMotor("demo-motor", motor.control_id, 40, "forward", 2000, active.id);
    advance(1000);
    expect(await api.motorStatus()).toMatchObject({ running: true, speed_percent: expect.closeTo(20, 6) });
    await expect(api.stopExperiment(active.id)).rejects.toThrow("spin-down");
    await expect(api.runMotor("demo-motor", motor.control_id, 40, "forward", 2000, active.id)).rejects.toThrow("stopping");
    await api.stopMotor();
    expect(await api.motorStatus()).toMatchObject({ stopping: true, target_speed_percent: 0 });
    advance(500);
    expect(await api.motorStatus()).toMatchObject({ stopping: true });
    advance(60 * 60 * 1000);
    expect(await api.motorStatus()).toMatchObject({ running: false, stopping: false, speed_percent: 0 });
    expect((await api.stopExperiment(active.id)).path).toBeNull();
    const next = await api.startExperiment("Lease expiry", "", "wifi");
    advance(1000);
    const restarted = await api.motorStatus();
    if (!restarted.available || !restarted.control_id) throw new Error("Missing simulated motor connection");
    await expect(api.runMotor("demo-motor", restarted.control_id, 60, "forward", 2000, active.id)).rejects.toThrow("Experiment changed");
    await expect(api.runMotor("demo-motor", motor.control_id, 60, "forward", 2000, next.id)).rejects.toThrow("control session changed");
    await api.runMotor("demo-motor", restarted.control_id, 60, "forward", 2000, next.id);
    advance(2200);
    expect(await api.motorStatus()).toMatchObject({ running: false, stopping: true, target_speed_percent: 0 });
    advance(10_000);
    expect(await api.motorStatus()).toMatchObject({ running: false, stopping: false, speed_percent: 0 });
  });

  it("supports live disarmed swash setup, verified parameter writes, and rejects unsupported operations", async () => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "Date", "performance"] });
    const api = new LinkHubApi("", new SimulatedBackend().fetch);
    const telemetry = new TelemetryStore(api);
    const passive = new PassiveController(api, telemetry, () => undefined, () => undefined);
    try {
      await telemetry.start();
      await passive.startSwash();
      await drive(passive.setSwashTarget({ roll: 0.3, pitch: -0.2, collective: 0.6 }));
      await vi.advanceTimersByTimeAsync(200);
      expect(isArmed(await api.status())).toBe(false);
      expect((await api.getParameter("RAWES_MODE")).value).toBe(6);
      const servo = telemetry.get("SERVO_OUTPUT_RAW")!.fields;
      expect(servo.servo1_raw).not.toBe(servo.servo2_raw);
      expect(servo.servo9_raw).toBe((await api.getParameter("SERVO9_MIN")).value);
      const motion = new VehicleMotion();
      motion.configureSwash(await api.getParameters(BLADE_PITCH_PARAMETERS));
      const batch = await api.queryMessages({ after: "v1:0", collapse: true });
      for (const record of batch.records) motion.accept(record, performance.now());
      expect(motion.bladePitch?.rollRad).toBeCloseTo(0.3 * 0.3, 3);
      expect(motion.bladePitch?.pitchRad).toBeCloseTo(-0.2 * 0.3, 3);
      expect(motion.bladePitch?.collectiveRad).toBeCloseTo(6.4 * Math.PI / 180, 3);
      await api.setParameter("H_COL_ANG_MAX", 20);
      const changed = await api.queryMessages({ after: batch.next_cursor });
      for (const record of changed.records) motion.accept(record, performance.now());
      expect(motion.bladePitch?.collectiveRad).toBeCloseTo(11.2 * Math.PI / 180, 3);
      await passive.stop();
      await api.setParameter("ATC_RAT_YAW_P", 0.22, false);
      expect((await api.getParameters(["ATC_RAT_YAW_P", "RAWES_MODE"])).get("ATC_RAT_YAW_P")?.value).toBe(0.22);
      await expect(api.setParameter("RAWES_MODE", 99)).rejects.toThrow("supports RAWES_MODE");
      await expect(api.sendRawMessage("NAMED_VALUE_FLOAT", { name: "INVENTED", value: 1 })).rejects.toThrow("Unsupported");
      expect(enumIs((await api.command(MavCmd.PREFLIGHT_REBOOT_SHUTDOWN, [1])).result, MavResult.UNSUPPORTED)).toBe(true);
      await expect(api.setMessageRates({ RPM: -1 })).rejects.toThrow("finite");
      await expect(api.getParameter("INVENTED")).rejects.toMatchObject({ status: 404 });
    } finally {
      telemetry.stop();
    }
  });

  it("uses edited PID gains in related yaw, servo and diagnostic telemetry", async () => {
    const response = async (gain: number) => {
      const { api, advance } = fixture();
      await api.startExperiment("Yaw gains", "", "wifi");
      advance(1000);
      await api.setParameter("ATC_RAT_YAW_P", gain, false);
      await api.setParameter("ATC_RAT_YAW_I", 0);
      await api.setMessageRates({ PID_TUNING: 100, ATTITUDE_QUATERNION: 100, SERVO_OUTPUT_RAW: 100 });
      await api.setParameter("RAWES_TEL_HZ", 100);
      await api.setArmed(true);
      await api.setParameter("RAWES_MODE", 2);
      expect(enumIs((await api.command(MavCmd.USER_1)).result, MavResult.DENIED)).toBe(true);
      await api.sendRawMessage("NAMED_VALUE_FLOAT", { name: "RAWES_THR", value: 0.342 });
      await api.command(MavCmd.USER_1);
      await api.setParameter("RAWES_MODE", 3);
      await api.command(MavCmd.USER_2);
      await api.sendRawMessage("NAMED_VALUE_FLOAT", { name: "RAWES_YOFF", value: 0.25 });
      // Compare the initial motor transient, before rate feedback closes the gain difference.
      advance(20);
      const batch = await api.queryMessages({ after: "v1:0", collapse: true });
      const latest = (name: string) => batch.records.find((record) => record.message === name)!;
      const pid = latest("PID_TUNING").fields;
      const attitude = latest("ATTITUDE_QUATERNION");
      expect(Number(pid.achieved)).toBeCloseTo(Number(attitude.fields.yawspeed), 5);
      expect(Number(pid.P)).toBeCloseTo(gain * (Number(pid.desired) - Number(pid.achieved)), 2);
      for (const [rate, error, speed] of [
        ["OL_RSP", "OL_RER", "rollspeed"],
        ["OL_PSP", "OL_PER", "pitchspeed"],
        ["OL_YSP", "OL_YER", "yawspeed"],
      ] as const) {
        const diag = latest("DEBUG_FLOAT_ARRAY");
        expect(diagValue(diag, error)).toBeCloseTo(diagValue(diag, rate)! - Number(attitude.fields[speed]), 6);
      }
      const output = diagValue(latest("DEBUG_FLOAT_ARRAY"), "YFF_U")!;
      expect(Number(latest("SERVO_OUTPUT_RAW").fields.servo9_raw)).toBeCloseTo(1000 + output * 1000, -1);
      expect(output).toBeCloseTo(diagValue(latest("DEBUG_FLOAT_ARRAY"), "YFF_T")! + Number(pid.P), 2);
      return eulerFromAttitudeQuaternion(attitude)!.yaw;
    };
    const slow = await response(0.05);
    const fast = await response(0.3);
    expect(slow).toBeGreaterThan(0);
    expect(fast).toBeGreaterThan(slow * 2);
  });

  it("feeds production motion, yaw and wobble readers with bounded monotonic journal data", async () => {
    const { api, advance } = fixture();
    const yaw = new YawModel();
    const wobble = new WobbleModel();
    const motion = new VehicleMotion();
    await api.setMessageRates({ ATTITUDE_QUATERNION: 50, RPM: 20 });
    let cursor = "v1:0";
    let previousTime = -Infinity;
    for (let index = 0; index < 40; index += 1) {
      advance(200);
      const batch = await api.queryMessages({ after: cursor, limit: 5000 });
      yaw.ingest(batch.records);
      wobble.ingest(batch.records);
      for (const record of batch.records) {
        expect(record.received_time_ns).toBeGreaterThanOrEqual(previousTime);
        previousTime = record.received_time_ns;
        motion.accept(record, index * 200);
      }
      cursor = batch.next_cursor;
    }
    expect(yaw.att.length).toBeGreaterThan(300);
    expect(yaw.pid.length).toBeGreaterThan(300);
    expect(yaw.rpm.length).toBeGreaterThan(100);
    expect(yaw.pid.v("rateAct").every(Number.isFinite)).toBe(true);
    expect(motion.attitude.length()).toBeCloseTo(1);
    const snapshot = wobble.snapshot();
    expect(snapshot.state).toBe("live");
    const all = await api.queryMessages({ after: "v1:0", limit: 60_000 });
    const first = await api.queryMessages({ after: "v1:0", limit: 2 });
    const rest = await api.queryMessages({ after: first.next_cursor, limit: 60_000 });
    expect(first.records.length + rest.records.length).toBe(all.records.length);
    await expect(api.queryMessages({ after: cursor, expectedGeneration: "wrong" })).rejects.toBeInstanceOf(LinkHubGenerationChanged);
    advance(24 * 60 * 60 * 1000);
    const resumed = await api.queryMessages({ after: cursor, limit: 60_000 });
    expect(resumed.records.length).toBeLessThan(1000);
  });
});
