import type { ParameterResult } from "./types";

const CYCLIC_GAIN = 0.45;
const ROLL_FACTOR = Math.cos(-60 * Math.PI / 180 + Math.PI / 2) * CYCLIC_GAIN;
const PITCH_FACTOR_CH3 = -CYCLIC_GAIN;

export interface SwashLimits {
  min: number;
  max: number;
  cyclic: number;
}

export function swashNeutralTrim(limits: SwashLimits): number {
  validateSwashLimits(limits);
  return Math.floor((limits.min + limits.max) / 2);
}

export interface SwashTarget {
  roll: number;
  pitch: number;
  collective: number;
}

export interface SwashServo {
  min: number;
  max: number;
  trim: number;
  reversed: boolean;
}

export interface SwashGeometry {
  type: number;
  collectiveReversed: boolean;
  linear: boolean;
  servos: readonly [SwashServo, SwashServo, SwashServo];
}

export const SWASH_GEOMETRY_PARAMETERS = [
  "H_SW_TYPE", "H_SW_COL_DIR", "H_SW_LIN_SVO",
  ...[1, 2, 3].flatMap((channel) =>
    ["FUNCTION", "MIN", "MAX", "TRIM", "REVERSED"].map((field) => `SERVO${channel}_${field}`)),
];

export const BLADE_PITCH_PARAMETERS = [
  ...SWASH_GEOMETRY_PARAMETERS,
  "H_COL_MIN", "H_COL_MAX", "H_COL_ANG_MIN", "H_COL_ANG_MAX",
];

function parameterValue(parameters: ReadonlyMap<string, ParameterResult>, name: string): number {
  const value = parameters.get(name)?.value;
  if (value === undefined || !Number.isFinite(value)) throw new Error(`${name} is missing or not finite.`);
  return value;
}

export function swashGeometryFromParameters(parameters: ReadonlyMap<string, ParameterResult>): SwashGeometry {
  const read = (name: string) => parameterValue(parameters, name);
  const flag = (name: string) => {
    const value = read(name);
    if (value !== 0 && value !== 1) throw new Error(`${name} must be 0 or 1.`);
    return value === 1;
  };
  const servo = (channel: number): SwashServo => {
    if (read(`SERVO${channel}_FUNCTION`) !== 32 + channel) {
      throw new Error(`Envelope requires SERVO${channel}_FUNCTION=${32 + channel}.`);
    }
    return {
      min: read(`SERVO${channel}_MIN`), max: read(`SERVO${channel}_MAX`),
      trim: read(`SERVO${channel}_TRIM`), reversed: flag(`SERVO${channel}_REVERSED`),
    };
  };
  return {
    type: read("H_SW_TYPE"), collectiveReversed: flag("H_SW_COL_DIR"), linear: flag("H_SW_LIN_SVO"),
    servos: [servo(1), servo(2), servo(3)],
  };
}

export interface BladePitchCalibration {
  geometry: SwashGeometry;
  min: number;
  max: number;
  minPitchRad: number;
  maxPitchRad: number;
}

export interface BladePitchState {
  rollRad: number;
  pitchRad: number;
  collectiveRad: number;
}

// Effective cyclic blade-pitch gain from beaupoil_2026.yaml; a visual estimate,
// not a calibration of the real Kaman flap/linkage response.
export const CYCLIC_BLADE_PITCH_GAIN_RAD = 0.3;

export function bladePitchCalibration(parameters: ReadonlyMap<string, ParameterResult>): BladePitchCalibration {
  const read = (name: string) => parameterValue(parameters, name);
  const geometry = swashGeometryFromParameters(parameters);
  const min = read("H_COL_MIN");
  const max = read("H_COL_MAX");
  swashServoEnvelope({ min, max, cyclic: 0 }, geometry);
  const minPitchRad = read("H_COL_ANG_MIN") * Math.PI / 180;
  const maxPitchRad = read("H_COL_ANG_MAX") * Math.PI / 180;
  if (minPitchRad >= maxPitchRad) throw new Error("Require H_COL_ANG_MIN < H_COL_ANG_MAX.");
  return { geometry, min, max, minPitchRad, maxPitchRad };
}

/** Same harmonic as simulation.swashplate.cyclic_to_blade_pitches. */
export function bladePitchAtAzimuth(state: BladePitchState, azimuth: number): number {
  return state.collectiveRad + state.rollRad * Math.sin(azimuth) + state.pitchRad * Math.cos(azimuth);
}

export function decodeH3ServoOutputs(
  pwm: readonly [number, number, number],
  calibration: BladePitchCalibration,
): SwashplateState | null {
  if (!pwm.every(Number.isFinite)) return null;
  const { geometry, min, max } = calibration;
  const undoServo = (value: number, servo: SwashServo) => {
    let output = (value - servo.trim) / 500 * (servo.reversed ? -1 : 1);
    if (geometry.linear) output = Math.sin(output / 1.145916) / 0.766044;
    return 1500 + output * 500;
  };
  const raw = decodeH3Swashplate(
    undoServo(pwm[0], geometry.servos[0]),
    undoServo(pwm[1], geometry.servos[1]),
    undoServo(pwm[2], geometry.servos[2]),
    1000, 2000,
  );
  if (!raw) return null;
  const collective = geometry.collectiveReversed ? 1 - raw.collective : raw.collective;
  return { roll: raw.roll, pitch: raw.pitch, collective: (collective * 1000 + 1000 - min) / (max - min) };
}

interface SwashServoRange {
  min: number;
  max: number;
  clipped: boolean;
}

export function swashServoEnvelope(
  limits: SwashLimits,
  geometry: SwashGeometry,
): readonly [SwashServoRange, SwashServoRange, SwashServoRange] {
  validateSwashLimits(limits);
  if (geometry.type !== 3) throw new Error("Calculated envelope requires H_SW_TYPE=3 (H3-120).");
  const collective = [limits.min, limits.max].map((value) => {
    const scaled = (value - 1000) / 1000;
    return 2 * (geometry.collectiveReversed ? 1 - scaled : scaled) - 1;
  });
  // AP caps the cyclic vector at H_CYC_MAX/4500 before its 0.45 swash gain.
  const cyclic = 2 * CYCLIC_GAIN * limits.cyclic / 4500;
  const low = Math.min(...collective) - cyclic;
  const high = Math.max(...collective) + cyclic;
  const linearize = (value: number) => geometry.linear
    ? Math.asin(0.766044 * Math.max(-1, Math.min(1, value))) * 1.145916
    : value;
  const calculate = (servo: SwashServo): SwashServoRange => {
    if (![servo.min, servo.max, servo.trim].every(Number.isFinite)
      || servo.min >= servo.max || servo.trim < servo.min || servo.trim > servo.max) {
      throw new Error("Invalid servo endpoint or trim calibration.");
    }
    const outputs = [low, high].map((value) => servo.trim
      + (servo.reversed ? -1 : 1) * 500 * linearize(value));
    const rawMin = Math.min(...outputs);
    const rawMax = Math.max(...outputs);
    return {
      min: Math.max(servo.min, Math.min(servo.max, rawMin)),
      max: Math.max(servo.min, Math.min(servo.max, rawMax)),
      clipped: rawMin < servo.min - 1e-6 || rawMax > servo.max + 1e-6
        || (geometry.linear && (low < -1 || high > 1)),
    };
  };
  return [calculate(geometry.servos[0]), calculate(geometry.servos[1]), calculate(geometry.servos[2])];
}

export function validateSwashLimits(limits: SwashLimits): void {
  if (![limits.min, limits.max, limits.cyclic].every(Number.isInteger)
    || limits.min < 800 || limits.max > 2200 || limits.min >= limits.max
    || limits.cyclic < 0 || limits.cyclic > 4500) {
    throw new Error("Require integer collective endpoints 800 <= min < max <= 2200 us and cyclic 0..4500 centidegrees.");
  }
}

export function validateSwashTarget(target: SwashTarget): void {
  if (![target.roll, target.pitch, target.collective].every(Number.isFinite)
    || Math.hypot(target.roll, target.pitch) > 1 + 1e-9
    || target.collective < 0 || target.collective > 1) {
    throw new Error("Swash target must be finite, inside the unit cyclic circle, with collective 0..1.");
  }
}

export function swashSweepTarget(progress: number, radius: number): { roll: number; pitch: number } {
  if (!Number.isFinite(progress) || !Number.isFinite(radius) || radius <= 0 || radius > 1) {
    throw new Error("Sweep requires finite progress and a radius above 0 and at most 100%.");
  }
  const t = Math.max(0, Math.min(1, progress));
  if (t === 0 || t === 1) return { roll: 0, pitch: 0 };
  const envelope = Math.min(1, t * 6, (1 - t) * 6) * radius;
  const angle = 2 * Math.PI * Math.max(0, Math.min(1, (t - 1 / 6) * 1.5));
  return { roll: envelope * Math.cos(angle), pitch: envelope * Math.sin(angle) };
}

export interface SwashplateState {
  roll: number;
  pitch: number;
  collective: number;
}

export interface SwashControlPositions {
  cyclicLeftRight: number;
  cyclicUpDown: number;
  collectiveUpDown: number;
}

const SWASH_TRIM_US = 1517;
const SWASH_SCALE_US = 500;
const SWASH_DISPLAY_TRAVEL = 0.7;

function clampUnit(value: number): number {
  return Math.max(-1, Math.min(1, value));
}

export function swashControlPositions(
  servo1Us: number,
  servo2Us: number,
  servo3Us: number,
): SwashControlPositions | null {
  const pwm = [servo1Us, servo2Us, servo3Us];
  if (!pwm.every(Number.isFinite)) {
    return null;
  }
  const [height1, height2, height3] = pwm.map(
    (value) => (value - SWASH_TRIM_US) / SWASH_SCALE_US * SWASH_DISPLAY_TRAVEL,
  );
  if (height1 === undefined || height2 === undefined || height3 === undefined) {
    return null;
  }
  const collectiveHeight = (height1 + height2 + height3) / 3;
  const tiltLongitudinal = (height1 - height2) / (Math.sqrt(3) / 2);
  const tiltLateral = 2 * (collectiveHeight - height3);
  return {
    cyclicLeftRight: clampUnit(tiltLateral / SWASH_DISPLAY_TRAVEL),
    cyclicUpDown: clampUnit(tiltLongitudinal / SWASH_DISPLAY_TRAVEL),
    collectiveUpDown: clampUnit(
      (collectiveHeight / 4) / (SWASH_DISPLAY_TRAVEL / 4),
    ),
  };
}

export function decodeH3Swashplate(
  servo1Us: number,
  servo2Us: number,
  servo3Us: number,
  hColMin: number,
  hColMax: number,
): SwashplateState | null {
  const values = [servo1Us, servo2Us, servo3Us, hColMin, hColMax];
  if (!values.every(Number.isFinite) || hColMax <= hColMin) {
    return null;
  }

  const output = [servo1Us, servo2Us, servo3Us]
    .map((pwm) => (((pwm - 1500) / 500) + 1) / 2);
  const [output1, output2, output3] = output;
  if (output1 === undefined || output2 === undefined || output3 === undefined) {
    return null;
  }

  const collectiveScaled = (output1 + output2 + output3) / 3;
  const roll = (output1 - output2) / (2 * ROLL_FACTOR);
  const pitch = (collectiveScaled - output3) / -PITCH_FACTOR_CH3;
  const collectiveScale = (hColMax - hColMin) * 0.001;
  const collectiveOffset = (hColMin - 1000) * 0.001;
  const collective = (collectiveScaled - collectiveOffset) / collectiveScale;
  return { roll, pitch, collective };
}
