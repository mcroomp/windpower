import { afterEach, describe, expect, it, vi } from "vitest";
import type { ExperimentController, VideoCheck } from "../src/experiment";
import { ExperimentButton } from "../src/experiment-button";
import { ExperimentStartupDialog } from "../src/experiment-startup-dialog";
import type { ExperimentInfo } from "../src/types";

class Element extends EventTarget {
  textContent: string | null = "";
  className = "";
  id = "";
  type = "";
  hidden = false;
  disabled = false;
  value = "";
  open = false;
  children: Element[] = [];
  attributes = new Map<string, string>();
  constructor(readonly tag: string) { super(); }
  setAttribute(name: string, value: string) { this.attributes.set(name, value); }
  append(...children: Element[]) { this.children.push(...children); }
  replaceChildren(...children: Element[]) { this.children = children; }
  showModal() { this.open = true; }
  close() { this.open = false; }
  remove() {}
  focus() {}
}

function fixture() {
  const body = new Element("body");
  vi.stubGlobal("document", { body, createElement: (tag: string) => new Element(tag) });
  let notify = () => {};
  const active: ExperimentInfo = {
    id: "run", name: "Run", description: "", stopping: false, run_id: "r", started_at_ns: 0,
    start_cursor: "v1:1", directory: "run", telemetry_profile: "wifi", elapsed_ns: 0,
    clock_sync: { state: "synchronized", server: "ntp", offset_ns: 0, round_trip_ns: 0, stratum: 2, synchronized_at_ns: 0 },
    snapshot: { state: "capturing", error: null, parameter_count: null, scripts: [], completed_at_ns: null },
  };
  const video: VideoCheck = { state: "pending", detail: "GoPro: waiting for recording" };
  const model = {
    active: null as ExperimentInfo | null, running: false, controlsReady: false, videoCheck: video,
    finalization: { visible: false },
    stop: vi.fn(async () => {}),
    onChange: (listener: () => void) => { notify = listener; return () => {}; },
  };
  const modal = new ExperimentStartupDialog(model as unknown as ExperimentController);
  const dialog = body.children[0]!;
  const buttons = dialog.children[4]!.children;
  return { active, video, model, modal, dialog, notify: () => notify(), close: buttons[0]!, stop: buttons[1]! };
}

afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

describe("experiment startup dialog", () => {
  it("shows indeterminate progress only for pending startup tasks", () => {
    const { active, video, model, modal, dialog, notify } = fixture();
    const rows = () => dialog.children[2]!.children;
    const progress = () => rows().flatMap((row) => row.children);
    modal.begin();
    expect(progress().map((element) => element.tag)).toEqual(["progress"]);
    expect(progress()[0]!.attributes.get("aria-label")).toBe("Start request: waiting for LinkHub");
    expect(progress()[0]!.attributes.has("value")).toBe(false);
    model.active = active;
    model.running = true;
    modal.started();
    expect(rows().map((row) => row.children.length)).toEqual([0, 1, 1]);
    expect(progress().every((element) => !element.attributes.has("value"))).toBe(true);
    active.snapshot.state = "complete";
    notify();
    expect(rows().map((row) => row.children.length)).toEqual([0, 0, 1]);
    video.state = "failed";
    video.detail = "Camera failed";
    notify();
    expect(progress()).toHaveLength(0);
    expect(dialog.open).toBe(true);
    modal.dispose();
  });

  it("stays open until snapshot and video are verified, then closes automatically", () => {
    const { active, video, model, modal, dialog, notify } = fixture();
    modal.begin();
    expect(dialog.open).toBe(true);
    model.active = active;
    model.running = true;
    notify();
    modal.started();
    expect(dialog.open).toBe(true);
    expect(dialog.children[2]!.children.map((row) => row.textContent)).toContain("Video: GoPro: waiting for recording");
    active.snapshot.state = "complete";
    notify();
    expect(dialog.open).toBe(true);
    video.state = "ready";
    video.detail = "Recordings verified";
    model.controlsReady = true;
    notify();
    expect(dialog.open).toBe(false);
    modal.dispose();
  });

  it("accepts a verified camera-free experiment, but not before the start response", () => {
    const { model, video, modal, dialog, notify } = fixture();
    modal.begin();
    video.state = "ready";
    video.detail = "No cameras connected";
    model.controlsReady = true;
    notify();
    expect(dialog.open).toBe(true);
    modal.started();
    expect(dialog.open).toBe(false);
    modal.dispose();
  });

  it("shows failed checks and allows stopping without claiming readiness", () => {
    const { active, video, model, modal, dialog, notify, close, stop } = fixture();
    modal.begin();
    model.active = active;
    model.running = true;
    active.snapshot.state = "failed";
    active.snapshot.error = "snapshot timeout";
    video.state = "failed";
    video.detail = "GoPro: SD full";
    modal.started();
    notify();
    expect(dialog.open).toBe(true);
    expect(dialog.children[2]!.children.map((row) => row.textContent)).toContain("Vehicle snapshot: failed — snapshot timeout");
    expect(close.hidden).toBe(false);
    stop.dispatchEvent(new Event("click"));
    expect(model.stop).toHaveBeenCalledOnce();
    expect(dialog.open).toBe(false);
    modal.dispose();
  });

  it("surfaces start and status failures and does not close on stale readiness", () => {
    const { model, modal, dialog, close } = fixture();
    modal.begin();
    modal.statusResult(new Error("network down"));
    model.controlsReady = true;
    modal.started();
    expect(dialog.open).toBe(true);
    expect(dialog.children[3]!.textContent).toContain("network down");
    expect(close.hidden).toBe(false);
    modal.statusResult(null);
    expect(dialog.open).toBe(false);
    modal.begin();
    modal.failed(new Error("start rejected"));
    expect(dialog.open).toBe(true);
    expect(dialog.children[3]!.textContent).toBe("start rejected");
    modal.dispose();
  });

  it("opens on form submission and waits for the real readiness signal after start returns", async () => {
    vi.useFakeTimers();
    const body = new Element("body");
    vi.stubGlobal("document", { body, createElement: (tag: string) => new Element(tag) });
    const fields = new Map<string, Element>();
    for (const id of ["form", "name", "description", "error", "confirm", "cancel"]) {
      fields.set(`#experiment-${id}`, new Element(id));
    }
    fields.get("#experiment-name")!.value = "Run";
    const formDialog = Object.assign(new Element("dialog"), {
      querySelector: (selector: string) => fields.get(selector),
    });
    let resolveStart!: () => void;
    const start = vi.fn(() => new Promise<void>((resolve) => { resolveStart = resolve; }));
    const listeners = new Set<() => void>();
    const model = {
      active: null, stage: "idle", running: false, controlsReady: false,
      videoCheck: { state: "pending", detail: "Waiting for video" },
      finalization: { visible: false, refresh: vi.fn(async () => {}) },
      onChange: (listener: () => void) => { listeners.add(listener); return () => listeners.delete(listener); },
      refresh: vi.fn(async () => null), refreshOnboardLogs: vi.fn(async () => {}),
      start, stop: vi.fn(async () => {}),
    };
    const button = new ExperimentButton(
      new Element("button") as unknown as HTMLButtonElement,
      formDialog as unknown as HTMLDialogElement,
      model as unknown as ExperimentController,
      vi.fn(),
    );
    fields.get("#experiment-form")!.dispatchEvent(new Event("submit", { cancelable: true }));
    const startup = body.children[1]!;
    expect(startup.open).toBe(true);
    expect(start).toHaveBeenCalledWith("Run", "");
    resolveStart();
    await Promise.resolve();
    expect(startup.open).toBe(true);
    model.controlsReady = true;
    for (const listener of listeners) listener();
    expect(startup.open).toBe(false);
    button.dispose();
  });
});
