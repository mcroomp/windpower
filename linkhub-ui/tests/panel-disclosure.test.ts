import { afterEach, describe, expect, it, vi } from "vitest";
import { PanelDisclosure } from "../src/panel-disclosure";

class Element extends EventTarget {
  id = "";
  className = "";
  textContent = "";
  hidden = false;
  type = "";
  parent: Element | null = null;
  childNodes: Element[] = [];
  readonly attributes = new Map<string, string>();
  private readonly classes = new Set<string>();
  readonly classList = {
    add: (value: string) => this.classes.add(value),
    toggle: (value: string, enabled: boolean) => enabled ? this.classes.add(value) : this.classes.delete(value),
  };
  append(...children: Element[]): void {
    for (const child of children) {
      if (child.parent) child.parent.childNodes = child.parent.childNodes.filter((candidate) => candidate !== child);
      this.childNodes.push(child);
      child.parent = this;
    }
  }
  replaceChildren(...children: Element[]): void {
    for (const child of this.childNodes) child.parent = null;
    this.childNodes = [];
    this.append(...children);
  }
  setAttribute(name: string, value: string): void { this.attributes.set(name, value); }
  querySelector(): Element | null {
    for (const child of this.childNodes) {
      if (child.attributes.has("data-panel-summary")) return child;
      const nested = child.querySelector();
      if (nested) return nested;
    }
    return null;
  }
}

function fixture(id: string) {
  const root = new Element();
  root.id = id;
  const summary = new Element();
  summary.setAttribute("data-panel-summary", "");
  const stop = new Element();
  summary.append(stop);
  const chart = new Element();
  root.append(summary, chart);
  vi.stubGlobal("document", { createElement: () => new Element() });
  const disclosure = new PanelDisclosure(root as unknown as HTMLElement, id);
  const row = root.childNodes[0]!;
  const button = row.childNodes[0]!;
  const details = root.childNodes[1]!;
  return { disclosure, root, row, button, details, summary, stop, chart };
}

afterEach(() => vi.unstubAllGlobals());

describe("active panel disclosure", () => {
  it("only hides details, retaining the same live controls and their listeners in the compact row", () => {
    const { disclosure, row, button, details, summary, stop, chart } = fixture("motor");
    const onStop = vi.fn();
    stop.addEventListener("click", onStop);
    expect(details.hidden).toBe(true);
    expect(button.attributes.get("aria-expanded")).toBe("false");
    expect(button.attributes.get("aria-controls")).toBe("motor-details");
    expect(row.childNodes[1]).toBe(summary);
    expect(details.childNodes).toEqual([chart]);
    button.dispatchEvent(new Event("click"));
    expect(details.hidden).toBe(false);
    button.dispatchEvent(new Event("click"));
    stop.dispatchEvent(new Event("click"));
    expect(details.hidden).toBe(true);
    expect(onStop).toHaveBeenCalledOnce();
    expect(row.childNodes[1]!.childNodes[0]).toBe(stop);
    disclosure.dispose();
  });

  it("allows several panels to stay expanded without resetting or replacing their contents", () => {
    const motor = fixture("motor");
    const yaw = fixture("yaw");
    motor.button.dispatchEvent(new Event("click"));
    yaw.button.dispatchEvent(new Event("click"));
    expect(motor.details.hidden).toBe(false);
    expect(yaw.details.hidden).toBe(false);
    motor.button.dispatchEvent(new Event("click"));
    expect(yaw.details.hidden).toBe(false);
    expect(yaw.details.childNodes[0]).toBe(yaw.chart);
    motor.disclosure.dispose();
    yaw.disclosure.dispose();
  });
});
