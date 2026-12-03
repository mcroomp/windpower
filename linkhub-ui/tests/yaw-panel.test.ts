import { afterEach, describe, expect, it, vi } from "vitest";
import { MavParamType } from "../src/generated/protocol";
import { mavEnum } from "../src/mav";
import type { ParameterResult } from "../src/types";
import { YawModel } from "../src/yaw-model";
import { YawPanel } from "../src/yaw-panel";

class Element extends EventTarget {
  className = "";
  textContent = "";
  disabled = false;
  hidden = false;
  children: Element[] = [];
  attributes = new Map<string, string>();
  classList = { toggle: vi.fn() };
  append(...children: Element[]): void { this.children.push(...children); }
  replaceChildren(...children: Element[]): void { this.children = children; }
  setAttribute(name: string, value: string): void { this.attributes.set(name, value); }
  add(): void {}
}

function parameter(name: string, value: number): ParameterResult {
  return { name, value, type: mavEnum(MavParamType.REAL32) };
}

function setup() {
  const elements: Element[] = [];
  vi.stubGlobal("document", {
    createElement: () => {
      const element = new Element();
      elements.push(element);
      return element;
    },
  });
  vi.stubGlobal("window", new EventTarget());
  vi.stubGlobal("Option", class {});
  vi.stubGlobal("ResizeObserver", class { observe(): void {} disconnect(): void {} });
  vi.stubGlobal("requestAnimationFrame", vi.fn(() => 1));
  vi.stubGlobal("cancelAnimationFrame", vi.fn());
  const values = new Map([
    ["ATC_RAT_YAW_P", 0.1], ["ATC_RAT_YAW_I", 0.02], ["ATC_RAT_YAW_D", 0],
  ]);
  const api = {
    getParameters: vi.fn(async () => new Map(
      [...values].map(([name, value]) => [name, parameter(name, value)]),
    )),
    getParameter: vi.fn(async (name: string) => parameter(name, values.get(name)!)),
    setParameter: vi.fn(async (name: string, value: number, _integer: boolean) => {
      values.set(name, Math.fround(value));
      return parameter(name, Math.fround(value));
    }),
  };
  const write = vi.fn();
  const panel = new YawPanel(document.createElement("section"), new YawModel(), api, write);
  const button = (label: string) => {
    const element = elements.find((element) => element.attributes.get("aria-label") === label);
    if (!element) throw new Error(`Missing button ${label}`);
    return element;
  };
  const status = elements.find((element) => element.className === "yaw-gain-status")!;
  const refresh = elements.find((element) => element.textContent === "Refresh gains")!;
  panel.open();
  return { panel, api, write, button, status, refresh, values };
}

async function settled(): Promise<void> {
  await vi.waitFor(() => {
    expect(vi.mocked(requestAnimationFrame)).toHaveBeenCalled();
  });
  await new Promise((resolve) => setTimeout(resolve, 0));
}

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe("Yaw PID gain controls", () => {
  it.each([
    ["P", 0.01], ["I", 0.01], ["D", 0.001],
  ])("increments %s from a fresh vehicle read and shows the confirmed float value", async (gain, step) => {
    const { api, button, values, status, panel } = setup();
    const plus = button(`Increase ATC_RAT_YAW_${gain} by ${step}`);
    expect(plus.disabled).toBe(true);
    await settled();
    expect(plus.disabled).toBe(false);
    values.set(`ATC_RAT_YAW_${gain}`, 0.2);
    plus.dispatchEvent(new Event("click"));
    expect(plus.disabled).toBe(true);
    plus.dispatchEvent(new Event("click"));
    await settled();
    expect(api.setParameter).toHaveBeenCalledExactlyOnceWith(`ATC_RAT_YAW_${gain}`, Number((0.2 + step).toPrecision(7)), false);
    expect(status.textContent).toContain("confirmed");
    panel.dispose();
  });

  it("decrements by the selected step and clamps to zero, disabling minus at zero", async () => {
    const { api, button, values, panel } = setup();
    await settled();
    const minus = button("Decrease ATC_RAT_YAW_P by 0.01");
    values.set("ATC_RAT_YAW_P", 0.005);
    minus.dispatchEvent(new Event("click"));
    await settled();
    expect(api.setParameter).toHaveBeenCalledExactlyOnceWith("ATC_RAT_YAW_P", 0, false);
    expect(minus.disabled).toBe(true);
    expect(button("Increase ATC_RAT_YAW_P by 0.01").disabled).toBe(false);
    panel.dispose();
  });

  it.each(["read failure", "write failure", "verification mismatch"])("surfaces %s and requires a refresh", async (failure) => {
    const { api, button, write, status, refresh, panel } = setup();
    await settled();
    if (failure === "read failure") api.getParameter.mockRejectedValueOnce(new Error("read failure"));
    if (failure === "write failure") api.setParameter.mockRejectedValueOnce(new Error("write failure"));
    if (failure === "verification mismatch") {
      api.setParameter.mockResolvedValueOnce(parameter("ATC_RAT_YAW_P", 0.1));
    }
    const plus = button("Increase ATC_RAT_YAW_P by 0.01");
    plus.dispatchEvent(new Event("click"));
    await settled();
    expect(status.textContent).toContain(failure);
    expect(write).toHaveBeenCalledWith(expect.stringContaining(failure), "error");
    expect(plus.disabled).toBe(true);
    refresh.dispatchEvent(new Event("click"));
    await settled();
    expect(plus.disabled).toBe(false);
    panel.dispose();
  });

  it("rejects incomplete or invalid gain reads without enabling writes", async () => {
    const { api, button, refresh, status, panel } = setup();
    await settled();
    api.getParameters.mockResolvedValueOnce(new Map([
      ["ATC_RAT_YAW_P", parameter("ATC_RAT_YAW_P", Number.NaN)],
    ]));
    refresh.dispatchEvent(new Event("click"));
    await settled();
    expect(status.textContent).toContain("Missing or invalid ATC_RAT_YAW_P");
    expect(button("Increase ATC_RAT_YAW_P by 0.01").disabled).toBe(true);
    expect(api.setParameter).not.toHaveBeenCalled();
    panel.dispose();
  });

  it("does not write after the pane closes during the pre-write read", async () => {
    const { api, button, panel, write } = setup();
    await settled();
    let finish!: (value: ParameterResult) => void;
    api.getParameter.mockReturnValueOnce(new Promise((resolve) => { finish = resolve; }));
    button("Increase ATC_RAT_YAW_P by 0.01").dispatchEvent(new Event("click"));
    panel.close();
    finish(parameter("ATC_RAT_YAW_P", 0.1));
    await settled();
    expect(api.setParameter).not.toHaveBeenCalled();
    expect(write).toHaveBeenCalledWith(expect.stringContaining("Panel closed"), "error");
    panel.dispose();
  });
});
