import { afterEach, describe, expect, it, vi } from "vitest";
import { CameraPanel } from "../src/camera-panel";
import type { CameraStatus } from "../src/types";

class Element extends EventTarget {
  textContent = "";
  innerHTML = "";
  className = "";
  hidden = false;
  open = false;
  src = "";
  children: Element[] = [];
  classList = { toggle: vi.fn() };
  replaceChildren(...children: Element[]) { this.children = children; }
  removeAttribute(name: string) { if (name === "src") this.src = ""; }
  showModal() { this.open = true; }
  close() {
    this.open = false;
    this.dispatchEvent(new Event("close"));
  }
}

function setup() {
  vi.useFakeTimers();
  const elements = new Map<string, Element>();
  const element = (selector: string) => {
    let found = elements.get(selector);
    if (!found) { found = new Element(); elements.set(selector, found); }
    return found;
  };
  const dialog = Object.assign(new Element(), { querySelector: element });
  vi.stubGlobal("document", { createElement: (tag: string) => tag === "dialog" ? dialog : new Element() });
  const status: CameraStatus = {
    url: null, reason: null, qr_svg: null, experiment_id: null, videos: [], now_ns: 0,
    phones: [{
      stream: "phone-1", label: "Tripod", recording: null, last_seen_ns: 0,
      capture: { width: 1280, height: 720, frame_rate: 59.94 },
    }],
  };
  const api = {
    cameraStatus: vi.fn(async () => status),
    cameraPreview: vi.fn(async (_stream: string): Promise<{ image: string | null }> => ({
      image: "data:image/jpeg;base64,/9j/2Q==",
    })),
  };
  const button = document.createElement("button");
  const panel = new CameraPanel(button, document.createElement("dialog"), api);
  const open = async () => {
    button.dispatchEvent(new Event("click"));
    await vi.advanceTimersByTimeAsync(0);
  };
  const select = async () => {
    const cameraButton = element("#camera-phones").children[0]?.children[0];
    if (!cameraButton) throw new Error("Missing camera preview button");
    cameraButton.dispatchEvent(new Event("click"));
    await vi.advanceTimersByTimeAsync(0);
  };
  return { panel, api, status, element, dialog, open, select };
}

afterEach(() => {
  vi.clearAllTimers();
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

describe("camera dialog previews", () => {
  it("shows capture metadata and fetches previews only after selecting a camera", async () => {
    const { panel, api, element, dialog, open, select } = setup();
    await open();
    const cameraButton = element("#camera-phones").children[0]?.children[0];
    expect(cameraButton?.textContent).toContain("Tripod: ready · 1280 × 720 · 59.94 fps");
    expect(api.cameraPreview).not.toHaveBeenCalled();
    await select();
    expect(api.cameraPreview).toHaveBeenCalledExactlyOnceWith("phone-1");
    expect(element("#camera-preview").hidden).toBe(false);
    expect(element("#camera-preview-image").src).toBe("data:image/jpeg;base64,/9j/2Q==");
    await vi.advanceTimersByTimeAsync(1_500);
    expect(api.cameraPreview).toHaveBeenCalledTimes(2);
    expect(element("#camera-phones").children[0]?.children[0]).toBe(cameraButton);
    dialog.close();
    await vi.advanceTimersByTimeAsync(3_000);
    expect(api.cameraPreview).toHaveBeenCalledTimes(2);
    expect(element("#camera-preview").hidden).toBe(true);
    expect(element("#camera-preview-image").src).toBe("");
    panel.dispose();
  });

  it("clears stale images on errors and disconnection, and reports frames not yet available", async () => {
    const { panel, api, status, element, open, select } = setup();
    await open();
    api.cameraPreview.mockResolvedValueOnce({ image: null });
    await select();
    expect(element("#camera-preview-status").textContent).toContain("Waiting for a preview frame");
    expect(element("#camera-preview-image").hidden).toBe(true);
    await vi.advanceTimersByTimeAsync(1_500);
    expect(element("#camera-preview-image").hidden).toBe(false);
    api.cameraPreview.mockRejectedValueOnce(new Error("Network unavailable"));
    await vi.advanceTimersByTimeAsync(1_500);
    expect(element("#camera-preview-image").hidden).toBe(true);
    expect(element("#camera-preview-status").textContent).toContain("Preview unavailable: Network unavailable");
    status.phones = [];
    await vi.advanceTimersByTimeAsync(1_500);
    expect(element("#camera-preview-status").textContent).toBe("Camera disconnected.");
    expect(element("#camera-preview-image").src).toBe("");
    panel.dispose();
  });

  it("does not restore a preview closed while its request is in flight", async () => {
    const { panel, api, element, open, select } = setup();
    await open();
    let finish = (_value: { image: string | null }) => {};
    api.cameraPreview.mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
    await select();
    element("#camera-preview-close").dispatchEvent(new Event("click"));
    finish({ image: "data:image/jpeg;base64,/9j/2Q==" });
    await vi.advanceTimersByTimeAsync(0);
    expect(element("#camera-preview").hidden).toBe(true);
    expect(element("#camera-preview-image").src).toBe("");
    panel.dispose();
  });

  it("does not leave a stale preview visible when status polling fails", async () => {
    const { panel, api, element, open, select } = setup();
    await open();
    await select();
    api.cameraStatus.mockRejectedValueOnce(new Error("Server offline"));
    await vi.advanceTimersByTimeAsync(1_500);
    expect(element("#camera-preview-image").hidden).toBe(true);
    expect(element("#camera-preview-status").textContent).toContain("Camera status unavailable: Server offline");
    panel.dispose();
  });
});
