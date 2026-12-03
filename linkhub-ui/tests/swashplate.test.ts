import { describe, expect, it } from "vitest";

import recording from "../src/demo/pumping-cycle.json";
import { MavParamType } from "../src/generated/protocol";
import { mavEnum } from "../src/mav";
import { bladePitchCalibration, decodeH3ServoOutputs, decodeH3Swashplate, swashControlPositions, swashNeutralTrim, swashServoEnvelope, swashSweepTarget, validateSwashLimits, type SwashGeometry } from "../src/swashplate";

describe("calibrated blade-pitch reconstruction", () => {
  function parameters(overrides: Record<string, number> = {}) {
    return new Map(Object.entries({ ...recording.parameters, ...overrides }).map(([name, value]) =>
      [name, { name, value, type: mavEnum(MavParamType.REAL32) }]));
  }

  it("undoes trims, individual reversals, linearization and collective direction before the H3 inverse", () => {
    const calibration = bladePitchCalibration(parameters({
      H_COL_MIN: 1200, H_COL_MAX: 1557, H_SW_COL_DIR: 1, H_SW_LIN_SVO: 1,
      SERVO1_TRIM: 1378, SERVO2_TRIM: 1401, SERVO3_TRIM: 1390,
      SERVO1_REVERSED: 1, SERVO2_REVERSED: 0, SERVO3_REVERSED: 1,
    }));
    const decoded = decodeH3ServoOutputs(
      [1118.187449209935, 1378.31591616124, 1150.4117295492076], calibration,
    );
    expect(decoded?.roll).toBeCloseTo(0.4, 10);
    expect(decoded?.pitch).toBeCloseTo(-0.2, 10);
    expect(decoded?.collective).toBeCloseTo(0.35, 10);
    expect(calibration.minPitchRad).toBeCloseTo(-2 * Math.PI / 180);
    expect(calibration.maxPitchRad).toBeCloseTo(12 * Math.PI / 180);
  });

  it("uses actual clipped servo outputs rather than reconstructing an unclipped demand", () => {
    const decoded = decodeH3ServoOutputs([2000, 1000, 1500], bladePitchCalibration(parameters()));
    expect(decoded?.roll).toBeCloseTo(1 / (0.9 * Math.sqrt(3) / 2));
    expect(decoded?.pitch).toBeCloseTo(0);
    expect(decoded?.collective).toBeCloseTo(0.5);
  });

  it("rejects missing, invalid and unsupported calibration instead of guessing blade pitch", () => {
    const missing = parameters();
    missing.delete("SERVO2_TRIM");
    expect(() => bladePitchCalibration(missing)).toThrow("SERVO2_TRIM");
    for (const [overrides, error] of [
      [{ H_SW_TYPE: 0 }, "H3-120"],
      [{ H_COL_ANG_MAX: -3 }, "H_COL_ANG_MIN"],
      [{ SERVO1_FUNCTION: 36 }, "SERVO1_FUNCTION=33"],
      [{ H_SW_COL_DIR: 2 }, "0 or 1"],
    ] as const) {
      expect(() => bladePitchCalibration(parameters(overrides))).toThrow(error);
    }
  });
});

describe("calculated H3-120 servo envelope", () => {
  function geometry(): SwashGeometry {
    const servo = { min: 1000, max: 2000, trim: 1500, reversed: false };
    return {
      type: 3, collectiveReversed: false, linear: false,
      servos: [{ ...servo }, { ...servo }, { ...servo }],
    };
  }

  it("includes full circular cyclic travel at both collective endpoints", () => {
    const ranges = swashServoEnvelope({ min: 1342, max: 1657, cyclic: 1000 }, geometry());
    for (const range of ranges) {
      expect(range.min).toBeCloseTo(1242, 8);
      expect(range.max).toBeCloseTo(1757, 8);
      expect(range.clipped).toBe(false);
    }
  });

  it("applies collective direction and each servo's trim and reversal", () => {
    const config = geometry();
    config.collectiveReversed = true;
    config.servos[0].trim = 1517;
    config.servos[0].reversed = true;
    config.servos[2].trim = 1520;
    const ranges = swashServoEnvelope({ min: 1342, max: 1657, cyclic: 1000 }, config);
    for (const [range, min, max] of [
      [ranges[0], 1259, 1774], [ranges[1], 1243, 1758], [ranges[2], 1263, 1778],
    ] as const) {
      expect(range.min).toBeCloseTo(min, 8);
      expect(range.max).toBeCloseTo(max, 8);
    }
  });

  it("shows clipping rather than predicting motion beyond servo endpoints", () => {
    for (const linear of [false, true]) {
      const config = geometry();
      config.linear = linear;
      for (const range of swashServoEnvelope({ min: 1000, max: 2000, cyclic: 4500 }, config)) {
        expect(range.min).toBeCloseTo(1000, 2);
        expect(range.max).toBeCloseTo(2000, 2);
        expect(range.clipped).toBe(true);
      }
    }
  });

  it("uses ArduPilot's nonlinear servo throw correction when enabled", () => {
    const config = geometry();
    config.linear = true;
    const [range] = swashServoEnvelope({ min: 1400, max: 1600, cyclic: 0 }, config);
    expect(range.min).toBeGreaterThan(1410);
    expect(range.min).toBeLessThan(1420);
    expect(range.max).toBeCloseTo(3000 - range.min, 8);
    expect(range.clipped).toBe(false);
  });

  it("rejects unsupported or invalid calibration instead of supplying defaults", () => {
    const config = geometry();
    config.type = 0;
    expect(() => swashServoEnvelope({ min: 1000, max: 2000, cyclic: 1000 }, config)).toThrow("H3-120");
    config.type = 3;
    config.servos[1].trim = NaN;
    expect(() => swashServoEnvelope({ min: 1000, max: 2000, cyclic: 1000 }, config)).toThrow("trim");
    expect(() => swashServoEnvelope({ min: NaN, max: 2000, cyclic: 1000 }, geometry())).toThrow();
  });
});

describe("swash calibration bounds", () => {
  it("uses the collective midpoint rounded down for every neutral trim", () => {
    expect(swashNeutralTrim({ min: 1200, max: 1557, cyclic: 1000 })).toBe(1378);
    expect(swashNeutralTrim({ min: 1200, max: 1600, cyclic: 0 })).toBe(1400);
    expect(() => swashNeutralTrim({ min: NaN, max: 1600, cyclic: 0 })).toThrow();
  });

  it("rejects inverted, non-finite, fractional, or out-of-range limits", () => {
    for (const limits of [
      { min: 1600, max: 1500, cyclic: 1000 },
      { min: 799, max: 2000, cyclic: 1000 },
      { min: 1000, max: 2201, cyclic: 1000 },
      { min: 1000.5, max: 2000, cyclic: 1000 },
      { min: 1000, max: 2000, cyclic: NaN },
      { min: 1000, max: 2000, cyclic: 4501 },
    ]) expect(() => validateSwashLimits(limits)).toThrow();
  });

  it("ramps in and out and stays inside the selected cyclic radius", () => {
    expect(swashSweepTarget(0, 0.5)).toEqual({ roll: 0, pitch: 0 });
    expect(swashSweepTarget(1, 0.5)).toEqual({ roll: 0, pitch: 0 });
    for (let index = 0; index <= 100; index++) {
      const point = swashSweepTarget(index / 100, 0.5);
      expect(Math.hypot(point.roll, point.pitch)).toBeLessThanOrEqual(0.5 + 1e-10);
    }
    expect(() => swashSweepTarget(0.5, 1.01)).toThrow();
  });
});

describe("decodeH3Swashplate", () => {
  it("decodes neutral outputs with default collective limits", () => {
    expect(decodeH3Swashplate(1500, 1500, 1500, 1000, 2000)).toEqual({
      roll: 0,
      pitch: 0,
      collective: 0.5,
    });

    describe("swashControlPositions", () => {
      it("matches the neutral Python passive-live widget position", () => {
        expect(swashControlPositions(1517, 1517, 1517)).toEqual({
          cyclicLeftRight: 0,
          cyclicUpDown: 0,
          collectiveUpDown: 0,
        });
      });

      it("matches Python widget cyclic and collective coordinates", () => {
        const positions = swashControlPositions(
          1773.6860279185587,
          1860.3139720814413,
          1667,
        );
        expect(positions?.cyclicLeftRight).toBeCloseTo(0.4, 10);
        expect(positions?.cyclicUpDown).toBeCloseTo(-0.2, 10);
        expect(positions?.collectiveUpDown).toBeCloseTo(0.5, 10);
      });
    });
  });

  it("matches the Python H3-120 inverse mixer", () => {
    const decoded = decodeH3Swashplate(
      1610.884572681199,
      1299.115427318801,
      1590,
      1000,
      2000,
    );
    expect(decoded?.roll).toBeCloseTo(0.4, 10);
    expect(decoded?.pitch).toBeCloseTo(-0.2, 10);
    expect(decoded?.collective).toBeCloseTo(0.5, 10);
  });

  it("uses the configured hardware collective limits", () => {
    const decoded = decodeH3Swashplate(1518, 1518, 1518, 1342, 1657);
    expect(decoded?.collective).toBeCloseTo(0.55873, 4);
  });
});
