import { afterEach, describe, expect, it, vi } from "vitest";
import { DemoTutorial } from "../src/demo/tutorial";

class Element extends EventTarget {
  className = "";
  textContent = "";
  innerHTML = "";
  value = "";
  readonly dataset: Record<string, string> = {};
  readonly style: Record<string, string> = {};
  readonly attributes = new Map<string, string>();
  readonly focus = vi.fn();
  readonly scrollIntoView = vi.fn();
  readonly remove = vi.fn();
  readonly click = vi.fn();
  bounds = { left: 900, top: 50, width: 100, height: 30 };
  getBoundingClientRect() { return this.bounds; }
  setAttribute(name: string, value: string) { this.attributes.set(name, value); }
  removeAttribute(name: string) { this.attributes.delete(name); }
}

function fixture() {
  const targets = new Map([
    ["#camera-button", new Element()],
    ["#experiment-button", new Element()],
    ["#terminal-input", new Element()],
    ['#motor-panel [data-role="on"]', new Element()],
  ]);
  const roles = new Map<string, Element>();
  const guide = Object.assign(new Element(), {
    querySelector: (selector: string) => {
      if (!roles.has(selector)) roles.set(selector, new Element());
      return roles.get(selector)!;
    },
  });
  const document = Object.assign(new EventTarget(), {
    body: { append: vi.fn() },
    createElement: () => guide,
    querySelector: (selector: string) => targets.get(selector) ?? null,
  });
  const window = Object.assign(new EventTarget(), { innerWidth: 1400, innerHeight: 900 });
  vi.stubGlobal("document", document);
  vi.stubGlobal("window", window);
  new DemoTutorial();
  const role = (name: string) => roles.get(`[data-role="${name}"]`)!;
  const next = () => role("next").dispatchEvent(new Event("click"));
  const highlighted = () => [...targets.entries()]
    .filter(([, target]) => target.attributes.has("data-demo-tutorial-target"))
    .map(([selector]) => selector);
  return { guide, targets, role, next, highlighted, window, document };
}

afterEach(() => vi.unstubAllGlobals());

describe("interactive demo tutorial", () => {
  it("introduces the UI, then guides cameras, experiment, passive command, motor and keyboard focus", () => {
    const { targets, next, highlighted, guide, role } = fixture();
    expect(highlighted()).toEqual([]);
    expect(role("next").focus).toHaveBeenCalled();
    next();
    expect(highlighted()).toEqual([]);
    next();
    expect(highlighted()).toEqual(["#camera-button"]);
    next();
    expect(highlighted()).toEqual(["#experiment-button"]);
    next();
    const input = targets.get("#terminal-input")!;
    input.value = "run passive";
    expect(highlighted()).toEqual(["#terminal-input"]);
    expect(input.focus).toHaveBeenCalled();
    next();
    expect(highlighted()).toEqual(['#motor-panel [data-role="on"]']);
    next();
    expect(highlighted()).toEqual(["#terminal-input"]);
    expect(role("next").textContent).toBe("Finish");
    next();
    expect(highlighted()).toEqual([]);
    expect(guide.remove).toHaveBeenCalledOnce();
    expect(input.value).toBe("run passive");
    expect(input.focus).toHaveBeenLastCalledWith({ preventScroll: true });
    for (const target of targets.values()) expect(target.click).not.toHaveBeenCalled();
  });

  it("skips from an active step, clears the red box and leaves user input and controls alone", () => {
    const { next, highlighted, guide, role, targets, window } = fixture();
    next();
    next();
    next();
    next();
    const input = targets.get("#terminal-input")!;
    input.value = "status";
    role("skip").dispatchEvent(new Event("click"));
    expect(highlighted()).toEqual([]);
    expect(guide.remove).toHaveBeenCalledOnce();
    expect(input.value).toBe("status");
    expect(input.focus).toHaveBeenLastCalledWith({ preventScroll: true });
    const position = { ...guide.dataset };
    window.dispatchEvent(new Event("resize"));
    expect(guide.dataset).toEqual(position);
    for (const target of targets.values()) expect(target.click).not.toHaveBeenCalled();
  });

  it("positions the non-modal guide away from its target after layout changes", () => {
    const { guide, targets, window, document, next } = fixture();
    next();
    next();
    expect(guide.attributes.get("role")).toBe("region");
    expect(guide.dataset).toMatchObject({ horizontal: "left", vertical: "bottom" });
    targets.get("#camera-button")!.bounds = { left: 20, top: 800, width: 100, height: 30 };
    window.dispatchEvent(new Event("resize"));
    expect(guide.dataset).toMatchObject({ horizontal: "right", vertical: "top" });
    targets.get("#camera-button")!.bounds.top = 20;
    document.dispatchEvent(new Event("scroll"));
    expect(guide.dataset.vertical).toBe("bottom");
  });

  it("limits guide height on small screens so the highlighted control stays clickable", () => {
    const { guide, targets, window, next } = fixture();
    next();
    next();
    window.innerWidth = 585;
    window.innerHeight = 439;
    const target = targets.get("#camera-button")!;
    target.bounds = { left: 235, top: 199, width: 108, height: 37 };
    window.dispatchEvent(new Event("resize"));
    expect(guide.dataset.vertical).toBe("bottom");
    const guideTop = window.innerHeight - 16 - Number.parseFloat(guide.style.maxHeight!);
    expect(guideTop).toBeGreaterThan(target.bounds.top + target.bounds.height);
    target.bounds.top = 350;
    window.dispatchEvent(new Event("resize"));
    expect(guide.dataset.vertical).toBe("top");
    expect(16 + Number.parseFloat(guide.style.maxHeight!)).toBeLessThan(target.bounds.top);
  });
});
