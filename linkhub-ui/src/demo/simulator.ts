import { Euler, Quaternion, Vector3 } from "three";
import { DIAG_KEYS, type DiagKey } from "../diag-array";
import {
  MavAutopilot, MavLandedState, MavModeFlag, MavSeverity, MavState, MavType,
  PidTuningAxis,
} from "../generated/protocol";
import { mavEnum } from "../mav";
import { MOTOR_TO_ROTOR_GEAR_RATIO } from "../vehicle-motion";
import type { JsonObject, MotorStatus, ParameterResult } from "../types";
import { DemoRateController } from "./rate-controller";

const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));
// Illustrative finite-torque governor, matching simulation/torque_model.py's structure.
const YAW_MOTOR_MAX_SPEED = 578; // rad/s at the motor shaft
const YAW_MOTOR_INERTIA = 0.02 / MOTOR_TO_ROTOR_GEAR_RATIO ** 2 + 1e-5;
const YAW_MOTOR_KP = 0.0052;
const YAW_MOTOR_MAX_TORQUE = 2;

/** Deliberately simple bench plant, not a flight controller or flight-physics port. */
export class DemoSimulator {
  armed = false;
  mode = 1;
  motorConnected = true;
  motorControlId = crypto.randomUUID();
  motorSpeed = 0;
  motorTarget = 0;
  motorDeadline = 0;
  motorDirection: "forward" | "reverse" = "forward";
  rotorRpm = 0;
  private readonly attitude = new Quaternion();
  private readonly anchor = new Quaternion();
  private readonly target = new Quaternion();
  private readonly rates = new Vector3();
  private readonly desiredRates = new Vector3();
  private readonly rollControl: DemoRateController;
  private readonly pitchControl: DemoRateController;
  private readonly yawControl: DemoRateController;
  private cyclicRoll = 0;
  private cyclicPitch = 0;
  private yawMotorSpeed = 0;
  private yawMotorTorque = 0;
  private fixedYawTrim = false;
  private runupAt: number | null = null;
  private previousMode = 0;
  private setupAt = 0;
  private readonly inputs = new Map<string, { value: number; at: number }>();

  constructor(readonly parameters: Map<string, ParameterResult>) {
    const parameter = (name: string) => this.parameter(name);
    this.rollControl = new DemoRateController("RLL", parameter);
    this.pitchControl = new DemoRateController("PIT", parameter);
    this.yawControl = new DemoRateController("YAW", parameter);
  }

  parameter(name: string): number {
    const parameter = this.parameters.get(name);
    if (!parameter) throw new Error(`Missing simulator parameter ${name}`);
    return parameter.value;
  }

  input(name: string, fallback = 0): number {
    return this.inputs.get(name)?.value ?? fallback;
  }

  setInput(name: string, value: number, time: number): void {
    this.inputs.set(name, { value, at: time });
  }

  arm(armed: boolean, time: number): void {
    this.armed = armed;
    this.runupAt = armed ? time + Math.max(this.parameter("H_RSC_RUNUP_TIME"), this.parameter("H_RSC_RAMP_TIME")) : null;
    if (!armed) {
      this.rollControl.reset();
      this.pitchControl.reset();
      this.yawControl.reset();
      this.cyclicRoll = this.cyclicPitch = 0;
    }
  }

  capture(): void {
    this.anchor.copy(this.attitude);
  }

  enterPassive(seed: number): void {
    this.capture();
    this.fixedYawTrim = seed >= 0;
    if (this.fixedYawTrim) this.setYawTrim(clamp(seed, 0, this.parameter("RAWES_YFF_MAX")));
  }

  private setYawTrim(value: number): void {
    const parameter = this.parameters.get("H_YAW_TRIM")!;
    this.parameters.set(parameter.name, { ...parameter, value });
  }

  motorStatus(time: number): MotorStatus {
    return {
      available: true, connected: this.motorConnected,
      device: this.motorConnected ? "Simulated bench motor" : null,
      device_id: this.motorConnected ? "demo-motor" : null,
      control_id: this.motorConnected ? this.motorControlId : null,
      running: this.motorTarget > 0,
      stopping: this.motorTarget === 0 && this.motorSpeed > 0,
      speed_percent: this.motorSpeed, target_speed_percent: this.motorTarget,
      direction: this.motorDirection,
      command_expires_in_ms: this.motorTarget > 0 ? Math.max(0, (this.motorDeadline - time) * 1000) : null,
      error: null,
    };
  }

  step(dt: number, time: number): string[] {
    const events: string[] = [];
    if (time >= this.motorDeadline && this.motorTarget > 0) {
      this.motorTarget = 0;
      this.motorControlId = crypto.randomUUID();
    }
    this.motorSpeed += clamp(this.motorTarget - this.motorSpeed, -20 * dt, 20 * dt);
    const desiredRpm = this.motorSpeed * 3;
    this.rotorRpm += (desiredRpm - this.rotorRpm) * -Math.expm1(-dt / 0.7);
    if (this.rotorRpm < 0.01) this.rotorRpm = 0;
    if (this.runupAt !== null && time >= this.runupAt) {
      events.push("Heli: runup complete");
      this.runupAt = null;
    }
    const rawesMode = this.parameter("RAWES_MODE");
    if (rawesMode === 6 && this.previousMode !== 6) this.setupAt = time;
    this.previousMode = rawesMode;
    const collective = this.inputs.get("RAWES_COL");
    if (rawesMode === 6 && time - Math.max(this.setupAt, collective?.at ?? 0) > 1) {
      const parameter = this.parameters.get("RAWES_MODE")!;
      this.parameters.set(parameter.name, { ...parameter, value: 0 });
      events.push("RAWES_COL timeout: neutral hold");
    }
    const passive = this.armed && this.mode === 20 && rawesMode === 3;
    this.target.copy(this.anchor);
    if (passive) {
      this.target.multiply(new Quaternion().setFromEuler(new Euler(
        this.input("RAWES_ROFF"), this.input("RAWES_POFF"), this.input("RAWES_YOFF"), "ZYX",
      )));
    }
    // Keep the fast governor/rate feedback stable independently of telemetry sampling.
    const steps = Math.max(1, Math.ceil(dt / 0.0025));
    for (let index = 0; index < steps; index += 1) {
      this.stepPlant(dt / steps, time - dt + (index + 1) * dt / steps, passive);
      this.stepControl(dt / steps, passive);
    }
    return events;
  }

  private stepPlant(dt: number, time: number, passive: boolean): void {
    if (dt <= 0) return;
    const motorCommand = passive ? this.yawControl.output : 0;
    const speedError = motorCommand * YAW_MOTOR_MAX_SPEED - this.yawMotorSpeed;
    const tau = this.armed ? YAW_MOTOR_INERTIA / YAW_MOTOR_KP : 0.35;
    const speedChange = clamp(
      speedError * -Math.expm1(-dt / tau),
      -YAW_MOTOR_MAX_TORQUE / YAW_MOTOR_INERTIA * dt,
      YAW_MOTOR_MAX_TORQUE / YAW_MOTOR_INERTIA * dt,
    );
    this.yawMotorSpeed += speedChange;
    this.yawMotorTorque = this.armed ? YAW_MOTOR_INERTIA * speedChange / dt : 0;
    const rotorSpeed = this.rotorRpm * 2 * Math.PI / 60;
    // Rigid gearing: an uncompensated spinning rotor carries the inner hub with it.
    this.rates.z = this.yawMotorSpeed / MOTOR_TO_ROTOR_GEAR_RATIO - rotorSpeed;
    // The bench mount reacts cyclic torque: only small rotor-driven vibration
    // tilts the body. Roll/pitch rate loops still drive the actual swash outputs.
    const previous = new Euler().setFromQuaternion(this.attitude, "ZYX");
    const vibration = Math.min(1, this.rotorRpm / 120) * 0.004;
    const roll = vibration * Math.sin(time * 2 * Math.PI * 1.2);
    const pitch = vibration * Math.cos(time * 2 * Math.PI * 1.2);
    const rollRate = (roll - previous.x) / dt;
    const pitchRate = (pitch - previous.y) / dt;
    const yawRate = (this.rates.z + pitchRate * Math.sin(roll)) / (Math.cos(roll) * Math.cos(pitch));
    this.rates.x = rollRate - yawRate * Math.sin(pitch);
    this.rates.y = pitchRate * Math.cos(roll) + yawRate * Math.sin(roll) * Math.cos(pitch);
    this.attitude.setFromEuler(new Euler(roll, pitch, previous.z + yawRate * dt, "ZYX"));
  }

  private stepControl(dt: number, passive: boolean): void {
    if (!passive) {
      this.rollControl.reset();
      this.pitchControl.reset();
      this.yawControl.reset();
      this.desiredRates.set(0, 0, 0);
      this.cyclicRoll = this.cyclicPitch = 0;
      return;
    }
    const error = this.attitude.clone().invert().multiply(this.target);
    const sign = error.w < 0 ? -1 : 1;
    const vector = new Vector3(error.x, error.y, error.z).multiplyScalar(sign);
    const length = vector.length();
    if (length > 0) vector.multiplyScalar(2 * Math.atan2(length, Math.abs(error.w)) / length);
    for (const [index, axis, rateAxis] of [[0, "RLL", "R"], [1, "PIT", "P"], [2, "YAW", "Y"]] as const) {
      let demand = vector.getComponent(index) * this.parameter(`ATC_ANG_${axis}_P`);
      const maxRate = this.parameter(`ATC_RATE_${rateAxis}_MAX`) * Math.PI / 180;
      if (maxRate > 0) demand = clamp(demand, -maxRate, maxRate);
      const previous = this.desiredRates.getComponent(index);
      const tc = this.parameter("ATC_INPUT_TC");
      const change = (demand - previous) * (tc > 0 ? -Math.expm1(-dt / tc) : 1);
      const maxChange = this.parameter(`ATC_ACC_${rateAxis}_MAX`) * Math.PI / 180 * dt;
      this.desiredRates.setComponent(index, previous + (maxChange > 0 ? clamp(change, -maxChange, maxChange) : change));
    }
    if (!this.fixedYawTrim && dt > 0) {
      const slope = (this.parameter("RAWES_YAW_SLP") || 0.504) * 1000 * 2 * Math.PI / 60;
      const trim = this.parameter("H_YAW_TRIM");
      const target = clamp(this.yawControl.output - this.rates.z / slope, 0, this.parameter("RAWES_YFF_MAX"));
      this.setYawTrim(trim + dt / (this.parameter("RAWES_YFF_TAU") + dt) * (target - trim));
    }
    this.rollControl.update(this.desiredRates.x, this.rates.x, dt, -1, 1);
    this.pitchControl.update(this.desiredRates.y, this.rates.y, dt, -1, 1);
    this.yawControl.update(this.desiredRates.z, this.rates.z, dt, 0, 1, this.parameter("H_YAW_TRIM"));
    const magnitude = Math.hypot(this.rollControl.output, this.pitchControl.output);
    const limit = this.parameter("H_CYC_MAX") / 4500;
    const scale = magnitude > limit ? limit / magnitude : 1;
    this.cyclicRoll = this.rollControl.output * scale;
    this.cyclicPitch = this.pitchControl.output * scale;
    this.rollControl.limited = this.pitchControl.limited = magnitude > limit;
  }

  messages(time: number): Record<string, JsonObject> {
    const rawesMode = this.parameter("RAWES_MODE");
    const passive = this.armed && this.mode === 20 && rawesMode === 3;
    const setup = !this.armed && rawesMode === 6;
    const collective = setup ? this.input("RAWES_COL", 0.5)
      : this.armed && rawesMode !== 0 ? this.input("RAWES_THR", 0.342) : 0.5;
    const cyclicRoll = setup ? this.input("RAWES_RLL") : this.cyclicRoll;
    const cyclicPitch = setup ? this.input("RAWES_PIT") : this.cyclicPitch;
    const pwm = this.swash(collective, cyclicRoll, cyclicPitch);
    const q = [this.attitude.w, this.attitude.x, this.attitude.y, this.attitude.z];
    const target = [this.target.w, this.target.x, this.target.y, this.target.z];
    const diag: Partial<Record<DiagKey, number>> = {
      YFF_T: passive ? this.parameter("H_YAW_TRIM") : 0,
      YFF_U: this.yawControl.output, YFF_GZ: this.rates.z,
      OL_RSP: this.rollControl.desired, OL_PSP: this.pitchControl.desired, OL_YSP: this.yawControl.desired,
      OL_RER: this.rollControl.desired - this.rates.x, OL_PER: this.pitchControl.desired - this.rates.y,
      OL_YER: this.yawControl.desired - this.rates.z, OL_COL: collective,
      ANCH_N: 0, ANCH_E: 0, ANCH_D: 0,
    };
    const mask = DIAG_KEYS.reduce((mask, key, index) => key in diag ? mask | (1 << index) : mask, 0);
    return {
      HEARTBEAT: {
        mavtype: mavEnum(MavType.HELICOPTER), autopilot: mavEnum(MavAutopilot.ARDUPILOTMEGA),
        base_mode: this.armed ? `${MavModeFlag.CUSTOM_MODE_ENABLED} | ${MavModeFlag.SAFETY_ARMED}` : MavModeFlag.CUSTOM_MODE_ENABLED,
        custom_mode: this.mode, system_status: mavEnum(this.armed ? MavState.ACTIVE : MavState.STANDBY), mavlink_version: 3,
      },
      ATTITUDE_QUATERNION: {
        time_boot_ms: Math.round(time * 1000), q1: q[0], q2: q[1], q3: q[2], q4: q[3],
        rollspeed: this.rates.x, pitchspeed: this.rates.y, yawspeed: this.rates.z, repr_offset_q: [0, 0, 0, 0],
      },
      ATTITUDE_TARGET: {
        time_boot_ms: Math.round(time * 1000), q: target, thrust: collective,
        body_roll_rate: this.rollControl.desired, body_pitch_rate: this.pitchControl.desired,
        body_yaw_rate: this.yawControl.desired, type_mask: "",
      },
      LOCAL_POSITION_NED: { time_boot_ms: Math.round(time * 1000), x: 0, y: 0, z: -4.5, vx: 0, vy: 0, vz: 0 },
      SERVO_OUTPUT_RAW: {
        time_usec: Math.round(time * 1e6), port: 0,
        servo1_raw: pwm[0], servo2_raw: pwm[1], servo3_raw: pwm[2],
        servo8_raw: this.armed ? 1900 : 1100,
        servo9_raw: Math.round(this.parameter("SERVO9_MIN") + this.yawControl.output * (this.parameter("SERVO9_MAX") - this.parameter("SERVO9_MIN"))),
      },
      PID_TUNING: {
        axis: mavEnum(PidTuningAxis.YAW), desired: this.yawControl.desired, achieved: this.rates.z,
        FF: this.yawControl.ff, P: this.yawControl.p, I: this.yawControl.i, D: this.yawControl.d, SRate: 0, PDmod: 1,
      },
      RPM: { rpm1: this.rotorRpm * MOTOR_TO_ROTOR_GEAR_RATIO, rpm2: -1 },
      DEBUG_FLOAT_ARRAY: { time_usec: Math.round(time * 1e6), name: "RAWES_DIAG", array_id: 1, data: [mask, ...DIAG_KEYS.map((key) => diag[key] ?? 0)] },
      EXTENDED_SYS_STATE: { landed_state: mavEnum(this.armed && rawesMode !== 0 ? MavLandedState.IN_AIR : MavLandedState.ON_GROUND) },
      BATTERY_STATUS: { id: 0, voltages: [24200, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535], current_battery: Math.round(100 + this.motorSpeed * 6), battery_remaining: 95 },
      ESC_TELEMETRY_9_TO_12: {
        rpm: [Math.round(this.yawMotorSpeed * 60 / (2 * Math.PI)), 0, 0, 0],
        current: [Math.round(Math.abs(this.yawMotorTorque) / (60 / (2 * Math.PI * 66)) * 100), 0, 0, 0],
        voltage: [2420, 0, 0, 0],
      },
    };
  }

  text(text: string): JsonObject {
    return { text, severity: mavEnum(MavSeverity.INFO), id: 0, chunk_seq: 0 };
  }

  private swash(collective: number, roll: number, pitch: number): number[] {
    const magnitude = Math.hypot(roll, pitch);
    const limit = this.parameter("H_CYC_MAX") / 4500;
    const scale = magnitude > limit ? limit / magnitude : 1;
    roll *= scale;
    pitch *= scale;
    let c = (this.parameter("H_COL_MIN") - 1000
      + collective * (this.parameter("H_COL_MAX") - this.parameter("H_COL_MIN"))) / 1000;
    if (this.parameter("H_SW_COL_DIR")) c = 1 - c;
    return [
      c + 0.45 * (Math.sqrt(3) / 2 * roll + 0.5 * pitch),
      c + 0.45 * (-Math.sqrt(3) / 2 * roll + 0.5 * pitch),
      c - 0.45 * pitch,
    ].map((value, index) => {
      let output = 2 * value - 1;
      if (this.parameter("H_SW_LIN_SVO")) output = Math.asin(0.766044 * clamp(output, -1, 1)) * 1.145916;
      if (this.parameter(`SERVO${index + 1}_REVERSED`)) output = -output;
      return Math.round(clamp(this.parameter(`SERVO${index + 1}_TRIM`) + 500 * output,
        this.parameter(`SERVO${index + 1}_MIN`), this.parameter(`SERVO${index + 1}_MAX`)));
    });
  }
}
