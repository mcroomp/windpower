import { describe, expect, it } from "vitest";
import {
  columnBins,
  estimateLag,
  interpolateAt,
  lowerBound,
  twistAboutBodyZ,
  upperBound,
  wrapPi,
  type Quat,
} from "../src/yaw-math";

function yawQuat(angle: number): Quat {
  return [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
}

describe("wrapPi", () => {
  it("wraps into [-pi, pi]", () => {
    expect(wrapPi(2.5 * Math.PI)).toBeCloseTo(Math.PI / 2, 9);
    expect(wrapPi(-3 * Math.PI / 2)).toBeCloseTo(Math.PI / 2, 9);
    expect(wrapPi(0.3)).toBeCloseTo(0.3, 12);
  });
});

describe("twistAboutBodyZ", () => {
  it("is the yaw difference without wrapping at 180 degrees", () => {
    const error = twistAboutBodyZ(yawQuat(-3.1), yawQuat(3.1));
    expect(error).toBeCloseTo(2 * Math.PI - 6.2, 9);
  });

  it("is signed positive when the vehicle is clockwise of the target", () => {
    expect(twistAboutBodyZ(yawQuat(0.3), yawQuat(0.1))).toBeCloseTo(0.2, 9);
    expect(twistAboutBodyZ(yawQuat(0.1), yawQuat(0.3))).toBeCloseTo(-0.2, 9);
  });

  it("treats q and -q as the same attitude", () => {
    const q = yawQuat(0.4);
    const negated: Quat = [-q[0], -q[1], -q[2], -q[3]];
    expect(twistAboutBodyZ(negated, yawQuat(0.1))).toBeCloseTo(0.3, 9);
  });

  it("ignores a tilt that both attitudes share, even with the rotor axis horizontal", () => {
    const tilt = (yaw: number): Quat => {
      // 90 degrees of pitch (rotor axis horizontal) then yaw about body z.
      const pitch: Quat = [Math.SQRT1_2, 0, Math.SQRT1_2, 0];
      const z = yawQuat(yaw);
      return [
        pitch[0] * z[0] - pitch[1] * z[1] - pitch[2] * z[2] - pitch[3] * z[3],
        pitch[0] * z[1] + pitch[1] * z[0] + pitch[2] * z[3] - pitch[3] * z[2],
        pitch[0] * z[2] - pitch[1] * z[3] + pitch[2] * z[0] + pitch[3] * z[1],
        pitch[0] * z[3] + pitch[1] * z[2] - pitch[2] * z[1] + pitch[3] * z[0],
      ];
    };
    expect(twistAboutBodyZ(tilt(0.5), tilt(0.2))).toBeCloseTo(0.3, 9);
  });
});

describe("search helpers", () => {
  const values = [1, 2, 2, 4];
  it("finds bounds", () => {
    expect(lowerBound(values, 2)).toBe(1);
    expect(upperBound(values, 2)).toBe(3);
    expect(lowerBound(values, 5)).toBe(4);
    expect(upperBound(values, 0)).toBe(0);
  });

  it("bins samples by time", () => {
    const bins = columnBins([0.1, 0.2, 0.6, 0.9], 0, 1, 2);
    expect(bins).toEqual([{ start: 0, end: 2 }, { start: 2, end: 4 }]);
  });

  it("interpolates and refuses to extrapolate", () => {
    expect(interpolateAt([0, 1], [0, 10], 0.25)).toBeCloseTo(2.5, 9);
    expect(interpolateAt([0, 1], [0, 10], 2)).toBeNaN();
    expect(interpolateAt([0, 1], [0, Number.NaN], 0.5)).toBeNaN();
  });
});

describe("estimateLag", () => {
  const dt = 0.01;
  const times = Array.from({ length: 1200 }, (_, index) => index * dt);
  const command = times.map((t) => Math.sin(2 * Math.PI * 0.7 * t) + 0.5 * Math.sin(2 * Math.PI * 2.3 * t));

  it("recovers a known delay", () => {
    const delay = 0.12;
    const response = times.map((t) =>
      Math.sin(2 * Math.PI * 0.7 * (t - delay)) + 0.5 * Math.sin(2 * Math.PI * 2.3 * (t - delay)));
    const lag = estimateLag({ t: times, v: command }, { t: times, v: response }, 0, 10);
    expect(lag?.lagS).toBeCloseTo(delay, 2);
    expect(lag?.correlation).toBeGreaterThan(0.95);
  });

  it("reports nothing for a flat signal or too little data", () => {
    const flat = times.map(() => 3);
    expect(estimateLag({ t: times, v: command }, { t: times, v: flat }, 0, 10)).toBeNull();
    expect(estimateLag({ t: times, v: command }, { t: times, v: command }, 0, 0.3)).toBeNull();
  });
});
