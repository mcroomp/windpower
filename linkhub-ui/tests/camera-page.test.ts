import { readFileSync } from "node:fs";
import { createContext, runInContext } from "node:vm";
import { describe, expect, it, vi } from "vitest";

const html = readFileSync(new URL("../../linkhub/src/camera.html", import.meta.url), "utf8");
const script = html.match(/<script>([\s\S]*?)<\/script>/)?.[1] ?? "";
if (!script) throw new Error("Camera page script not found");

class Element extends EventTarget {
  constructor(readonly id: string) { super(); }
  value = "";
  disabled = false;
  hidden = false;
  textContent = "";
  className = "";
  srcObject: unknown = null;
  readyState = 0;
  videoWidth = 0;
  videoHeight = 0;
  options: { value: string; disabled: boolean }[] = [];
}

class Recorder extends EventTarget {
  mimeType: string;
  videoBitsPerSecond = 12_000_000;
  state = "inactive";
  constructor(_stream: unknown, readonly options: { mimeType: string }) {
    super();
    this.mimeType = options.mimeType;
  }
  start() { this.state = "recording"; }
  stop() {
    this.state = "inactive";
    this.dispatchEvent(new Event("stop"));
  }
}

function setup(
  saved: Record<string, string> = {}, permission = "prompt",
  supportedTypes = ["video/mp4", "video/webm"], reportedMime?: string,
) {
  const elements = new Map([...html.matchAll(/\bid="([^"]+)"/g)].map((match) => {
    const id = match[1]!;
    return [id, new Element(id)];
  }));
  const element = (id: string) => {
    const found = elements.get(id);
    if (!found) throw new Error(`Missing camera element: ${id}`);
    return found;
  };
  for (const match of html.matchAll(/<select\b[^>]*id="([^"]+)"[^>]*>([\s\S]*?)<\/select>/g)) {
    element(match[1]!).options = [...match[2]!.matchAll(/<option value="([^"]+)"/g)]
      .map((option) => ({ value: option[1]!, disabled: false }));
  }
  element("resolution").value = "auto";
  element("frame-rate").value = "auto";
  const storage = new Map(Object.entries(saved));
  const localStorage = {
    getItem: (key: string) => storage.get(key) ?? null,
    setItem: (key: string, value: string) => { storage.set(key, value); },
    removeItem: (key: string) => { storage.delete(key); },
  };
  const track = {
    addEventListener: vi.fn(),
    removeEventListener: vi.fn(),
    stop: vi.fn(),
    getSettings: vi.fn(() => ({ width: 1920, height: 1080, frameRate: 30 })),
    getCapabilities: vi.fn<() => MediaTrackCapabilities>().mockReturnValue({}),
    applyConstraints: vi.fn<(constraints: MediaTrackConstraints) => Promise<void>>().mockResolvedValue(),
  };
  const stream = { getTracks: () => [track], getVideoTracks: () => [track] };
  const getUserMedia = vi.fn<(constraints: MediaStreamConstraints) => Promise<typeof stream>>().mockResolvedValue(stream);
  const server: { active: { id: string; name: string } | null } = { active: null };
  const drawImage = vi.fn();
  const canvas = {
    width: 0, height: 0,
    getContext: vi.fn(() => ({ drawImage })),
    toDataURL: vi.fn(() => "data:image/jpeg;base64,/9j/2Q=="),
  };
  const fetch = vi.fn(async (_url: string, _init?: RequestInit) => ({
    ok: true, json: async () => ({ active: server.active }),
  }));
  const recorders: Recorder[] = [];
  class DeviceRecorder extends Recorder {
    static isTypeSupported(type: string) { return supportedTypes.includes(type); }
    constructor(stream: unknown, options: { mimeType: string }) {
      super(stream, options);
      if (reportedMime !== undefined) this.mimeType = reportedMime;
      recorders.push(this);
    }
  }
  const context = createContext({
    document: { getElementById: element, addEventListener: vi.fn(), createElement: vi.fn(() => canvas) },
    navigator: {
      mediaDevices: { getUserMedia },
      permissions: { query: async () => ({ state: permission }) },
    },
    window: { isSecureContext: true, MediaRecorder: DeviceRecorder },
    MediaRecorder: DeviceRecorder, Blob, crypto,
    localStorage, sessionStorage: localStorage,
    setInterval: vi.fn(() => 1), clearInterval: vi.fn(), setTimeout,
    fetch,
  });
  runInContext(script, context);
  return { context, element, storage, track, stream, getUserMedia, server, canvas, fetch, recorders };
}

describe("phone camera capture settings", () => {
  it("leaves bitrate automatic and reports the selected encoder settings only while recording", async () => {
    const mime = "video/mp4;codecs=avc1.42E01E,mp4a.40.2";
    const { context, server, recorders, fetch } = setup({}, "prompt", ["video/mp4"], mime);
    await runInContext("enableCamera()", context);
    server.active = { id: "run", name: "Run" };
    await runInContext("sendHeartbeat()", context);
    expect(recorders[0]!.options).toEqual({ mimeType: "video/mp4" });
    await runInContext("sendHeartbeat()", context);
    const capture = () => {
      const request = fetch.mock.calls.filter(([url]) => url.includes("/heartbeat")).at(-1)?.[1];
      if (typeof request?.body !== "string") throw new Error("Missing heartbeat JSON");
      return JSON.parse(request.body).capture;
    };
    expect(capture()).toMatchObject({ mime_type: mime, video_bits_per_second: 12_000_000 });
    server.active = null;
    await runInContext("sendHeartbeat()", context);
    await runInContext("sendHeartbeat()", context);
    expect(capture()).toMatchObject({ mime_type: null, video_bits_per_second: null });
  });

  it.each([
    [["video/mp4", "video/webm"], "video/mp4"],
    [["video/webm"], "video/webm"],
    [["video/webm;codecs=vp8,opus"], "video/webm;codecs=vp8,opus"],
  ])("records using the first supported container and uploads its actual MIME type", async (supported, expected) => {
    const { context, server, recorders, fetch } = setup({}, "prompt", supported);
    await runInContext("enableCamera()", context);
    server.active = { id: "run", name: "Run" };
    await runInContext("sendHeartbeat()", context);
    const recorder = recorders[0]!;
    expect(recorder.mimeType).toBe(expected);
    expect(recorder.state).toBe("recording");
    const event = new Event("dataavailable");
    Object.defineProperty(event, "data", { value: new Blob(["video"]) });
    recorder.dispatchEvent(event);
    await vi.waitFor(() => {
      const upload = fetch.mock.calls.find(([url]) => url.includes("/video/"));
      expect(upload?.[1]?.headers).toEqual({ "Content-Type": expected });
    });
  });

  it.each(["video/mp4;codecs=avc1.42E01E", ""])(
    "uses the recorder-reported MIME type or its requested container when reported as %s",
    async (reportedMime) => {
      const { context, server, recorders, fetch } = setup({}, "prompt", ["video/mp4"], reportedMime);
      await runInContext("enableCamera()", context);
      server.active = { id: "run", name: "Run" };
      await runInContext("sendHeartbeat()", context);
      const event = new Event("dataavailable");
      Object.defineProperty(event, "data", { value: new Blob(["video"]) });
      recorders[0]!.dispatchEvent(event);
      await vi.waitFor(() => {
        const upload = fetch.mock.calls.find(([url]) => url.includes("/video/"));
        expect(upload?.[1]?.headers).toEqual({ "Content-Type": reportedMime || "video/mp4" });
      });
    },
  );

  it("reports an unsupported recorder instead of claiming a video format", async () => {
    const { context, server, recorders, element } = setup({}, "prompt", []);
    await runInContext("enableCamera()", context);
    server.active = { id: "run", name: "Run" };
    await runInContext("sendHeartbeat()", context);
    expect(recorders).toHaveLength(0);
    expect(element("status").className).toBe("error");
    expect(element("status").textContent).toContain("does not support MP4 or WebM");
    expect(element("state").textContent).not.toContain("Recording");
  });

  it("disables presets outside reported ranges without probing combinations", async () => {
    const { context, element, track, getUserMedia } = setup();
    track.getCapabilities.mockReturnValue({
      width: { min: 640, max: 1920 }, height: { min: 480, max: 1080 }, frameRate: { min: 24, max: 60 },
    });
    await runInContext("enableCamera()", context);
    expect(element("resolution").options.filter((option) => !option.disabled).map((option) => option.value))
      .toEqual(["auto", "640x480", "1280x720", "1920x1080"]);
    expect(element("frame-rate").options.filter((option) => !option.disabled).map((option) => option.value))
      .toEqual(["auto", "24", "25", "30", "50", "60"]);
    expect(element("capability-status").textContent).toContain("Options outside reported camera ranges are disabled");
    expect(track.applyConstraints).not.toHaveBeenCalled();
    expect(getUserMedia).toHaveBeenCalledOnce();
  });

  it("checks dimensions independently and refreshes partial ranges after applying settings", async () => {
    const { context, element, track } = setup();
    track.getCapabilities.mockReturnValueOnce({
      width: { min: 640, max: 3840 }, height: { min: 480, max: 1080 }, frameRate: { min: 15, max: 60 },
    });
    await runInContext("enableCamera()", context);
    expect(element("resolution").options.find((option) => option.value === "3840x2160")?.disabled).toBe(true);
    track.getCapabilities.mockReturnValue({
      width: { min: 1280, max: 1280 }, height: { min: 720, max: 2160 },
    });
    element("resolution").value = "1280x720";
    await runInContext("applySettings()", context);
    expect(element("resolution").options.filter((option) => !option.disabled).map((option) => option.value))
      .toEqual(["auto", "1280x720"]);
    expect(element("frame-rate").options.every((option) => !option.disabled)).toBe(true);
  });

  it("clears the previous camera's range restrictions when capture is lost", async () => {
    const { context, element, track } = setup();
    track.getCapabilities.mockReturnValue({
      width: { min: 640, max: 1280 }, height: { min: 480, max: 720 }, frameRate: { min: 15, max: 30 },
    });
    await runInContext("enableCamera()", context);
    expect(element("frame-rate").options.find((option) => option.value === "60")?.disabled).toBe(true);
    await runInContext("cameraLost()", context);
    expect(element("resolution").options.every((option) => !option.disabled)).toBe(true);
    expect(element("frame-rate").options.every((option) => !option.disabled)).toBe(true);
    expect(element("capability-status").textContent).toBe("Enable the camera to check supported ranges.");
  });

  it("still rejects unsupported combinations that fit the individual capability ranges", async () => {
    const { context, element, track } = setup();
    track.getCapabilities.mockReturnValue({
      width: { min: 640, max: 3840 }, height: { min: 480, max: 2160 }, frameRate: { min: 15, max: 60 },
    });
    await runInContext("enableCamera()", context);
    element("resolution").value = "3840x2160";
    element("frame-rate").value = "60";
    track.applyConstraints.mockRejectedValueOnce(new Error("4K at 60 fps is unsupported"));
    await runInContext("applySettings()", context);
    expect(track.applyConstraints).toHaveBeenCalledWith(expect.objectContaining({
      width: { exact: 3840 }, height: { exact: 2160 }, frameRate: { exact: 60 },
    }));
    expect(element("status").className).toBe("error");
    expect(element("status").textContent).toContain("4K at 60 fps is unsupported");
  });

  it.each(["missing", "empty", "throws"])("keeps presets available and explains %s capabilities", async (mode) => {
    const { context, element, track, stream } = setup();
    if (mode === "missing") Object.defineProperty(track, "getCapabilities", { value: undefined });
    if (mode === "throws") track.getCapabilities.mockImplementation(() => { throw new Error("Cannot read ranges"); });
    await runInContext("enableCamera()", context);
    expect(element("resolution").options.every((option) => !option.disabled)).toBe(true);
    expect(element("frame-rate").options.every((option) => !option.disabled)).toBe(true);
    expect(element("capability-status").textContent).toMatch(/ranges (are unavailable|unavailable:)/);
    expect(element("preview").srcObject).toBe(stream);
    if (mode === "throws") expect(element("capability-status").className).toBe("error");
  });

  it.each([[1920, 1080, 480, 270], [1080, 1920, 270, 480]])(
    "sends capture metadata and a bounded thumbnail for %ix%i video",
    async (width, height, thumbnailWidth, thumbnailHeight) => {
      const { context, element, canvas, fetch } = setup();
      await runInContext("enableCamera()", context);
      Object.assign(element("preview"), { readyState: 2, videoWidth: width, videoHeight: height });
      await runInContext("sendHeartbeat()", context);
      expect(canvas.width).toBe(thumbnailWidth);
      expect(canvas.height).toBe(thumbnailHeight);
      expect(canvas.toDataURL).toHaveBeenCalledWith("image/jpeg", 0.6);
      const request = fetch.mock.calls.at(-1)?.[1];
      if (typeof request?.body !== "string") throw new Error("Missing heartbeat JSON");
      expect(JSON.parse(request.body).capture).toEqual({
        width: 1920, height: 1080, frame_rate: 30, mime_type: null, video_bits_per_second: null,
        preview: "data:image/jpeg;base64,/9j/2Q==",
      });
    },
  );

  it("reports thumbnail errors without blocking experiment heartbeats", async () => {
    const { context, element, canvas, fetch } = setup();
    await runInContext("enableCamera()", context);
    Object.assign(element("preview"), { readyState: 2, videoWidth: 1920, videoHeight: 1080 });
    canvas.toDataURL.mockImplementationOnce(() => { throw new Error("Canvas unavailable"); });
    await runInContext("sendHeartbeat()", context);
    expect(element("status").textContent).toContain("Camera preview unavailable: Canvas unavailable");
    const request = fetch.mock.calls.at(-1)?.[1];
    if (typeof request?.body !== "string") throw new Error("Missing heartbeat JSON");
    expect(JSON.parse(request.body).capture.preview).toBeNull();
  });

  it("reduces oversized thumbnails before sending the heartbeat", async () => {
    const { context, element, canvas, fetch } = setup();
    await runInContext("enableCamera()", context);
    Object.assign(element("preview"), { readyState: 2, videoWidth: 1920, videoHeight: 1080 });
    canvas.toDataURL.mockReturnValueOnce(`data:image/jpeg;base64,${"A".repeat(128 * 1024)}`);
    await runInContext("sendHeartbeat()", context);
    expect(canvas.toDataURL).toHaveBeenCalledTimes(2);
    expect(canvas.width).toBe(360);
    expect(canvas.height).toBe(203);
    const request = fetch.mock.calls.at(-1)?.[1];
    if (typeof request?.body !== "string") throw new Error("Missing heartbeat JSON");
    const frame = JSON.parse(request.body).capture.preview;
    expect(frame).toBe("data:image/jpeg;base64,/9j/2Q==");
    expect(frame.length).toBeLessThanOrEqual(128 * 1024);
  });

  it("requests exact selected settings, saves them, and displays the actual capture settings", async () => {
    const { context, element, storage, track, getUserMedia } = setup();
    element("resolution").value = "1280x720";
    element("frame-rate").value = "60";
    track.getSettings.mockReturnValue({ width: 1280, height: 720, frameRate: 60 });
    await runInContext("enableCamera()", context);

    expect(getUserMedia).toHaveBeenCalledExactlyOnceWith({
      video: {
        facingMode: { ideal: "environment" }, width: { exact: 1280 },
        height: { exact: 720 }, frameRate: { exact: 60 },
      },
      audio: true,
    });
    expect(element("capture-settings").textContent).toBe("Capturing 1280 × 720 · 60 fps");
    expect(storage.get("linkhub-camera-resolution")).toBe("1280x720");
    expect(storage.get("linkhub-camera-frame-rate")).toBe("60");
  });

  it("reports unsupported initial settings even when the browser error has no message", async () => {
    const { context, element, getUserMedia, storage } = setup();
    element("frame-rate").value = "240";
    getUserMedia.mockRejectedValue(Object.assign(new Error(""), {
      name: "OverconstrainedError", constraint: "frameRate",
    }));
    await runInContext("enableCamera()", context);
    expect(element("status").textContent).toContain("OverconstrainedError (frameRate)");
    expect(element("status").className).toBe("error");
    expect(element("enable").disabled).toBe(false);
    expect(element("frame-rate").disabled).toBe(false);
    expect(storage.has("linkhub-camera-frame-rate")).toBe(false);
  });

  it("retains the previous default and restores saved selections during automatic reconnection", async () => {
    const initial = setup();
    await runInContext("enableCamera()", initial.context);
    expect(initial.getUserMedia).toHaveBeenCalledWith({
      video: { facingMode: { ideal: "environment" }, width: { ideal: 1920 }, height: { ideal: 1080 } },
      audio: true,
    });
    const resumed = setup({ "linkhub-camera-resolution": "3840x2160", "linkhub-camera-frame-rate": "24" }, "granted");
    await vi.waitFor(() => expect(resumed.getUserMedia).toHaveBeenCalledOnce());
    expect(resumed.getUserMedia.mock.calls[0]?.[0].video).toMatchObject({
      width: { exact: 3840 }, height: { exact: 2160 }, frameRate: { exact: 24 },
    });
  });

  it("applies changes without replacing the stream and reports unsupported combinations without saving them", async () => {
    const { context, element, track, stream, storage, getUserMedia } = setup();
    await runInContext("enableCamera()", context);
    element("resolution").value = "640x480";
    element("frame-rate").value = "15";
    track.getSettings.mockReturnValue({ width: 640, height: 480, frameRate: 15 });
    await runInContext("applySettings()", context);
    expect(track.applyConstraints).toHaveBeenCalledWith({
      facingMode: { ideal: "environment" }, width: { exact: 640 },
      height: { exact: 480 }, frameRate: { exact: 15 },
    });
    expect(element("capture-settings").textContent).toBe("Capturing 640 × 480 · 15 fps");

    element("frame-rate").value = "240";
    track.applyConstraints.mockRejectedValueOnce(new Error("Unsupported frameRate"));
    await runInContext("applySettings()", context);
    expect(element("status").className).toBe("error");
    expect(element("status").textContent).toContain("Unsupported frameRate");
    expect(element("capture-settings").textContent).toBe("Capturing 640 × 480 · 15 fps");
    expect(storage.get("linkhub-camera-frame-rate")).toBe("15");
    expect(element("preview").srcObject).toBe(stream);
    expect(track.stop).not.toHaveBeenCalled();
    expect(getUserMedia).toHaveBeenCalledOnce();
    expect(element("apply-settings").disabled).toBe(false);
  });

  it("waits for pending settings before recording and locks settings until the experiment stops", async () => {
    const { context, element, server, track } = setup();
    await runInContext("enableCamera()", context);
    let finish = () => {};
    track.applyConstraints.mockImplementationOnce(() => new Promise<void>((resolve) => { finish = resolve; }));
    const applying = runInContext("applySettings()", context);
    server.active = { id: "experiment", name: "Flight" };
    await runInContext("sendHeartbeat()", context);
    expect(element("state").textContent).not.toContain("Recording:");
    expect(element("resolution").disabled).toBe(true);
    finish();
    await applying;
    await runInContext("sendHeartbeat()", context);
    expect(element("state").textContent).toContain("Recording: Flight");
    expect(element("resolution").disabled).toBe(true);
    expect(element("frame-rate").disabled).toBe(true);
    expect(element("apply-settings").disabled).toBe(true);
    await runInContext("applySettings()", context);
    expect(track.applyConstraints).toHaveBeenCalledOnce();

    server.active = null;
    await runInContext("sendHeartbeat()", context);
    expect(element("resolution").disabled).toBe(false);
    expect(element("frame-rate").disabled).toBe(false);
    expect(element("apply-settings").disabled).toBe(false);
  });
});
