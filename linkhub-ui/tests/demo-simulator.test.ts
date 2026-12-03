import { describe, expect, it } from "vitest";
import { eulerFromQuaternion } from "../src/attitude";
import recording from "../src/demo/pumping-cycle.json";
import { DemoRateController } from "../src/demo/rate-controller";
import { DemoSimulator } from "../src/demo/simulator";
import { MavParamType } from "../src/generated/protocol";
import { mavEnum } from "../src/mav";
import { decodeH3Swashplate } from "../src/swashplate";

function fixture() {
  const parameters = new Map(Object.entries(recording.parameters).map(([name, value]) =>
    [name, { name, value, type: mavEnum(MavParamType.REAL32) }]));
  const model = new DemoSimulator(parameters);
  let time = 0;
  const set = (name: string, value: number) => {
    const parameter = parameters.get(name);
    if (!parameter) throw new Error(`Unknown test parameter ${name}`);
    parameters.set(name, { ...parameter, value });
  };
  set("RAWES_MODE", 0);
  set("H_YAW_TRIM", 0);
  const run = (seconds: number) => {
    for (let tick = 0; tick < Math.round(seconds * 100); tick += 1) {
      time += 0.01;
      model.step(0.01, time);
    }
    return model.messages(time);
  };
  const passive = (seed = -1) => {
    model.arm(true, time);
    model.mode = 20;
    set("RAWES_MODE", 3);
    model.enterPassive(seed);
  };
  const rotor = () => {
    model.motorTarget = 40;
    model.motorDeadline = Infinity;
  };
  const angles = () => {
    const q = model.messages(time).ATTITUDE_QUATERNION!;
    return eulerFromQuaternion(Number(q.q1), Number(q.q2), Number(q.q3), Number(q.q4))!;
  };
  return { model, set, run, passive, rotor, angles };
}

describe("synthetic bench plant and control cascade", () => {
  it("rotates the disarmed hub with the rotor, then stops as the external drive spins down", () => {
    const { model, run, rotor, angles } = fixture();
    expect(run(1).ATTITUDE_QUATERNION!.yawspeed).toBe(0);
    rotor();
    const messages = run(6);
    expect(model.rotorRpm).toBeGreaterThan(119);
    expect(messages.ATTITUDE_QUATERNION!.yawspeed).toBeCloseTo(-model.rotorRpm * 2 * Math.PI / 60, 6);
    expect(messages.ESC_TELEMETRY_9_TO_12!.rpm).toEqual([0, 0, 0, 0]);
    const before = angles().yaw;
    run(0.1);
    expect(Math.abs(Math.atan2(Math.sin(angles().yaw - before), Math.cos(angles().yaw - before)))).toBeGreaterThan(1);
    model.motorTarget = 0;
    expect(Math.abs(Number(run(12).ATTITUDE_QUATERNION!.yawspeed))).toBeLessThan(0.001);
  });

  it("needs actual compensation to hold heading, even when armed", () => {
    const off = fixture();
    off.set("ATC_RAT_YAW_P", 0);
    off.set("ATC_RAT_YAW_I", 0);
    off.passive(0);
    off.rotor();
    expect(Number(off.run(12).ATTITUDE_QUATERNION!.yawspeed)).toBeLessThan(-12);

    const on = fixture();
    on.passive();
    on.rotor();
    const messages = on.run(12);
    expect(Math.abs(Number(messages.ATTITUDE_QUATERNION!.yawspeed))).toBeLessThan(0.03);
    expect(Math.abs(on.angles().yaw)).toBeLessThan(0.03);
    expect(on.model.parameter("H_YAW_TRIM")).toBeGreaterThan(0.2);
    const motorRpm = Number((messages.ESC_TELEMETRY_9_TO_12!.rpm as number[])[0]);
    expect(motorRpm / 10).toBeCloseTo(on.model.rotorRpm, 0);
  });

  it("reports finite motor acceleration and coast-down instead of throttle-derived RPM", () => {
    const { model, set, passive, run } = fixture();
    set("ATC_RAT_YAW_P", 0);
    set("ATC_RAT_YAW_I", 0);
    passive(0.5);
    model.step(0, 0);
    const first = model.messages(0);
    expect(first.SERVO_OUTPUT_RAW!.servo9_raw).toBe(1500);
    expect(first.ESC_TELEMETRY_9_TO_12!.rpm).toEqual([0, 0, 0, 0]);
    const second = run(0.01);
    const rpm = Number((second.ESC_TELEMETRY_9_TO_12!.rpm as number[])[0]);
    expect(rpm).toBeGreaterThan(0);
    expect(rpm).toBeLessThan(1000);
    const steadyRpm = Number((run(1).ESC_TELEMETRY_9_TO_12!.rpm as number[])[0]);
    expect(steadyRpm).toBeGreaterThan(rpm);
    model.arm(false, 2);
    const disarmed = run(0.01);
    const coastingRpm = Number((disarmed.ESC_TELEMETRY_9_TO_12!.rpm as number[])[0]);
    expect(disarmed.SERVO_OUTPUT_RAW!.servo9_raw).toBe(1000);
    expect(coastingRpm).toBeGreaterThan(0);
    expect(coastingRpm).toBeLessThan(steadyRpm);
    expect(Number((run(5).ESC_TELEMETRY_9_TO_12!.rpm as number[])[0])).toBe(0);
  });

  it("retains cyclic travel against the bench restraint and uses live roll/pitch rate gains", () => {
    const response = (powered: boolean, gains: boolean) => {
      const fixtureState = fixture();
      const { model, set, passive, rotor, run, angles } = fixtureState;
      passive();
      if (powered) rotor();
      run(8);
      if (!gains) {
        for (const axis of ["RLL", "PIT"]) {
          for (const term of ["P", "I", "D", "FF"]) set(`ATC_RAT_${axis}_${term}`, 0);
        }
        // Clear accumulated I terms through the normal disabled state.
        set("RAWES_MODE", 0);
        run(0.01);
        set("RAWES_MODE", 3);
      }
      model.setInput("RAWES_ROFF", 0.15, 8);
      model.setInput("RAWES_POFF", -0.1, 8);
      const messages = run(4);
      const servo = messages.SERVO_OUTPUT_RAW!;
      return {
        angles: angles(),
        swash: decodeH3Swashplate(
          Number(servo.servo1_raw), Number(servo.servo2_raw), Number(servo.servo3_raw),
          model.parameter("H_COL_MIN"), model.parameter("H_COL_MAX"),
        )!,
      };
    };
    const stationary = response(false, true);
    expect(stationary.angles.roll).toBe(0);
    expect(stationary.angles.pitch).toBe(0);
    expect(stationary.swash.roll).toBeGreaterThan(0.1);
    expect(stationary.swash.pitch).toBeLessThan(-0.1);
    const disabled = response(true, false);
    expect(disabled.swash.roll).toBeCloseTo(0, 3);
    expect(disabled.swash.pitch).toBeCloseTo(0, 3);
    const controlled = response(true, true);
    expect(Math.abs(controlled.angles.roll)).toBeLessThanOrEqual(0.004);
    expect(Math.abs(controlled.angles.pitch)).toBeLessThanOrEqual(0.004);
    expect(controlled.swash.roll).toBeGreaterThan(0.1);
    expect(controlled.swash.pitch).toBeLessThan(-0.1);
  });

  it("bounds and unwinds the rate integrator at actuator saturation", () => {
    const { model, set } = fixture();
    for (const [term, value] of Object.entries({ P: 1, I: 1, D: 0, FF: 0, FLTT: 0, FLTE: 0, IMAX: 0.3 })) {
      set(`ATC_RAT_YAW_${term}`, value);
    }
    const control = new DemoRateController("YAW", (name) => model.parameter(name));
    for (let tick = 0; tick < 100; tick += 1) control.update(2, 0, 0.01, 0, 1);
    expect(control.output).toBe(1);
    expect(control.i).toBeCloseTo(0.02);
    for (let tick = 0; tick < 100; tick += 1) control.update(0, 0, 0.01, 0, 1);
    expect(control.i).toBeCloseTo(0.02);
    control.update(0, 0.01, 0.01, 0, 1);
    expect(control.i).toBeLessThan(0.02);
    control.reset();
    expect(control.output).toBe(0);
    expect(control.i).toBe(0);
  });
});
